// SPDX-License-Identifier: AGPL-3.0-only
//! The Python `RcpClient` (`crates/cerulion_py/python`) against this daemon's
//! binary: one `estop` stops the robot after a daemon restart, and with a lease
//! the daemon rejects. Needs `python3` 3.10 or newer; no wheel is needed.

use std::io::{BufRead, BufReader, Write};
use std::net::{Ipv4Addr, SocketAddr, TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Command, ExitStatus, Stdio};
use std::sync::{mpsc, Arc};
use std::time::{Duration, Instant};

use cerulion_core::{message::ShmMessage, wire::MaxSliceLen, TransportManager};
use cerulion_rcpd::tools::{latch_path, ESTOP_TOOL};
use cerulion_rcpd::{RCP_ENV, TOKEN_ENV};
use native_ros2_messages::std_msgs::String as RosString;
use serde_json::{json, Value};
use serial_test::serial;

const TIMEOUT: Duration = Duration::from_secs(60);
const POLL: Duration = Duration::from_millis(2);
const TOKEN: &str = "python-client-test-token";
const PATHS: [&str; 2] = ["estop", "call_tool"];

/// Connects, then answers one JSON line per command line.
const CLIENT: &str = r#"
import json
import sys

from cerulion.rcp import RcpClient, RcpError

client = RcpClient(sys.argv[1], token=sys.argv[2], timeout=30.0)
client.connect()
print(json.dumps({"session": client.session_id}), flush=True)
for line in sys.stdin:
    command = json.loads(line)
    try:
        if command["do"] == "estop":
            result = client.estop(reason=command["reason"])
        elif command["do"] == "call_tool":
            result = client.call_tool("estop", {"reason": command["reason"]})
        elif command["do"] == "set_lease":
            result = client.set_lease(command["lease_id"], command["fencing_token"])
        elif command["do"] == "clear_lease":
            result = client.clear_lease()
        else:
            result = client.call_tool("arm.step", {})
        reply = {"ok": result}
    except RcpError as exc:
        reply = {"error": type(exc).__name__, "code": exc.code, "text": str(exc)}
    reply["session"] = client.session_id
    print(json.dumps(reply), flush=True)
"#;

struct Setup {
    dir: tempfile::TempDir,
    prefix: String,
    addr: SocketAddr,
    rcp: Option<&'static str>,
}

impl Setup {
    fn new(tag: &str, rcp: Option<&'static str>) -> Self {
        let dir = tempfile::tempdir().expect("tempdir");
        let prefix = format!("rcpd_python_{tag}_{}", std::process::id());
        std::fs::write(
            dir.path().join("rcp.yaml"),
            format!(
                "robot: python_bot\njournal:\n  calls_topic: /{prefix}/calls\n  \
                 results_topic: /{prefix}/results\ntools:\n  - {{ name: arm.step, \
                 description: Step., safety_class: reversible, timeout_ms: 5000, \
                 input_schema: {{ type: object, properties: {{}} }} }}\n"
            ),
        )
        .expect("write manifest");
        for home in ["home", "cerulion_home"] {
            std::fs::create_dir(dir.path().join(home)).expect("create home");
        }
        let free = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).expect("bind a free port");
        let addr = free.local_addr().expect("local address");
        Self {
            dir,
            prefix,
            addr,
            rcp,
        }
    }

    fn path(&self, name: &str) -> PathBuf {
        self.dir.path().join(name)
    }

    fn latch_file(&self) -> PathBuf {
        latch_path(&self.path("receipts.jsonl"))
    }

    fn start(&self) -> Daemon {
        let log = self.path("rcpd.log");
        let stderr = std::fs::File::create(&log).expect("create log");
        let mut command = Command::new(env!("CARGO_BIN_EXE_cerulion-rcpd"));
        command
            .arg("--manifest")
            .arg(self.path("rcp.yaml"))
            .arg("--receipts")
            .arg(self.path("receipts.jsonl"))
            .args(["--http", &self.addr.to_string()])
            .env("HOME", self.path("home"))
            .env("CERULION_HOME", self.path("cerulion_home"))
            .env(TOKEN_ENV, TOKEN)
            .env_remove(cerulion_rcpd::eye::JEV_KEY_FILE_ENV)
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(stderr);
        match self.rcp {
            Some(value) => command.env(RCP_ENV, value),
            None => command.env_remove(RCP_ENV),
        };
        let mut daemon = Daemon(command.spawn().expect("run cerulion-rcpd"));
        let deadline = Instant::now() + TIMEOUT;
        while TcpStream::connect_timeout(&self.addr, Duration::from_secs(1)).is_err() {
            let exited = daemon.0.try_wait().expect("poll cerulion-rcpd");
            assert!(
                exited.is_none() && Instant::now() < deadline,
                "cerulion-rcpd is not serving ({exited:?}): {}",
                read(&log)
            );
            std::thread::sleep(POLL);
        }
        daemon
    }
}

fn read(path: &Path) -> String {
    std::fs::read_to_string(path).unwrap_or_default()
}

struct Daemon(Child);

impl Daemon {
    /// Ctrl-C, the daemon's own shutdown path.
    fn stop(mut self) {
        let sent = Command::new("kill")
            .args(["-INT", &self.0.id().to_string()])
            .status()
            .expect("run kill");
        assert!(sent.success(), "kill -INT: {sent}");
        let status = wait(&mut self.0);
        assert!(status.success(), "cerulion-rcpd shut down with {status}");
    }
}

impl Drop for Daemon {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

fn wait(child: &mut Child) -> ExitStatus {
    let deadline = Instant::now() + TIMEOUT;
    loop {
        if let Some(status) = child.try_wait().expect("poll child") {
            return status;
        }
        assert!(Instant::now() < deadline, "the process did not exit");
        std::thread::sleep(POLL);
    }
}

struct PythonClient {
    child: Child,
    stdin: ChildStdin,
    replies: mpsc::Receiver<String>,
    stderr: PathBuf,
    session: Value,
}

impl PythonClient {
    fn connect(setup: &Setup) -> Self {
        let source = Path::new(env!("CARGO_MANIFEST_DIR")).join("../cerulion_py/python");
        let stderr = setup.path("python.log");
        let mut child = Command::new("python3")
            .args(["-B", "-c", CLIENT])
            .arg(format!("http://{}/mcp", setup.addr))
            .arg(TOKEN)
            .env("PYTHONPATH", source)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(std::fs::File::create(&stderr).expect("create log"))
            .spawn()
            .expect("run python3");
        let stdin = child.stdin.take().expect("stdin");
        let stdout = child.stdout.take().expect("stdout");
        let (tx, replies) = mpsc::channel();
        std::thread::spawn(move || {
            for line in BufReader::new(stdout).lines().map_while(Result::ok) {
                let _ = tx.send(line);
            }
        });
        let mut client = Self {
            child,
            stdin,
            replies,
            stderr,
            session: Value::Null,
        };
        client.session = client.reply()["session"].clone();
        assert!(client.session.is_string(), "the daemon issues a session");
        client
    }

    fn reply(&self) -> Value {
        let line = self
            .replies
            .recv_timeout(TIMEOUT)
            .unwrap_or_else(|e| panic!("no reply from python3: {e}; {}", read(&self.stderr)));
        serde_json::from_str(&line).expect("one JSON line")
    }

    fn send(&mut self, command: Value) -> Value {
        writeln!(self.stdin, "{command}").expect("write command");
        self.reply()
    }
}

impl Drop for PythonClient {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

/// The graph's end of the journal: calls arrive on `calls` and are answered on `results`.
struct Graph {
    manager: Arc<TransportManager>,
    prefix: String,
}

impl Graph {
    fn new(prefix: &str) -> Self {
        Self {
            manager: TransportManager::init_default().expect("transport"),
            prefix: prefix.to_owned(),
        }
    }

    /// Run `act`, acknowledging every call that arrives until it returns.
    fn calls_during<T>(&self, act: impl FnOnce() -> T + Send) -> (T, Vec<Value>)
    where
        T: Send,
    {
        let calls = self
            .manager
            .create_subscriber(&format!("/{}/calls", self.prefix))
            .expect("subscribe to calls");
        let mut results = self
            .manager
            .create_publisher_simple(
                &format!("/{}/results", self.prefix),
                MaxSliceLen::const_new(4096),
            )
            .expect("publish results");
        let mut seen = Vec::new();
        let done = std::thread::scope(|scope| {
            let worker = scope.spawn(act);
            loop {
                let finished = worker.is_finished();
                let before = seen.len();
                calls
                    .try_receive(|message| {
                        let frame = RosString::build_reader(message.payload());
                        let call: Value =
                            serde_json::from_str(frame.data().expect("text")).expect("JSON call");
                        let answer = json!({"call_id": call["call_id"], "ok": true});
                        results
                            .loan_proxy::<RosString>()
                            .expect("loan")
                            .set_data(&answer.to_string())
                            .expect("answer");
                        seen.push(call);
                    })
                    .expect("receive");
                if seen.len() == before {
                    if finished {
                        break;
                    }
                    std::thread::sleep(POLL);
                }
            }
            worker.join()
        });
        (
            done.unwrap_or_else(|panic| std::panic::resume_unwind(panic)),
            seen,
        )
    }
}

/// The reply reports success, and the only call the graph received is this
/// estop: its reason and the `call_id` in the reply. A latch that was already
/// closed cannot produce either. Under RCP 2 the estop also carries the
/// generation of the daemon's first stop.
fn assert_this_estop_arrived(
    reply: &Value,
    calls: &[Value],
    reason: &str,
    stop_generation: Option<u64>,
) {
    let answer = &reply["ok"];
    assert_eq!(answer["estopped"], true, "{reply}");
    assert_eq!(answer["graph_acknowledged"], true, "{reply}");
    let [call] = calls else {
        panic!("expected one call, got {calls:?}");
    };
    assert_eq!(call["tool"], ESTOP_TOOL);
    let mut args = json!({ "reason": reason });
    if let Some(generation) = stop_generation {
        args["stop_generation"] = json!(generation);
    }
    assert_eq!(call["args"], args);
    assert!(call["call_id"].is_u64());
    assert_eq!(call["call_id"], answer["call_id"]);
}

fn assert_latched(client: &mut PythonClient) {
    let refused = client.send(json!({"do": "arm.step"}));
    assert_eq!(refused["error"], "RcpEstopError", "{refused}");
}

fn estop_once_after_a_restart(path: &str, rcp: Option<&'static str>) {
    let setup = Setup::new(&format!("restart_{path}_{}", rcp.unwrap_or("unset")), rcp);
    let graph = Graph::new(&setup.prefix);
    let first = setup.start();
    let mut client = PythonClient::connect(&setup);
    first.stop();
    let second = setup.start();
    let starts_latched = rcp == Some("2");
    assert_eq!(setup.latch_file().exists(), starts_latched);

    let reason = format!("halt through {path}");
    let (reply, calls) = graph.calls_during(|| client.send(json!({"do": path, "reason": reason})));

    assert_this_estop_arrived(&reply, &calls, &reason, starts_latched.then_some(1));
    assert!(reply["session"].is_string());
    assert_ne!(reply["session"], client.session, "a new session");
    if starts_latched {
        assert!(setup.latch_file().exists());
    } else {
        assert_eq!(read(&setup.latch_file()), format!("{reason}\n"));
    }
    assert_latched(&mut client);
    second.stop();
}

#[test]
#[serial]
fn one_python_estop_after_a_restart_latches_and_reaches_the_graph() {
    for path in PATHS {
        estop_once_after_a_restart(path, None);
    }
}

#[test]
#[serial]
fn one_python_estop_after_a_restart_reaches_the_graph_when_the_daemon_starts_latched() {
    for path in PATHS {
        estop_once_after_a_restart(path, Some("2"));
    }
}

#[test]
#[serial]
fn a_python_estop_with_a_lease_the_daemon_rejects_latches_and_reaches_the_graph() {
    for path in PATHS {
        let setup = Setup::new(&format!("lease_{path}"), None);
        let graph = Graph::new(&setup.prefix);
        let daemon = setup.start();
        let mut client = PythonClient::connect(&setup);
        client.send(json!({"do": "set_lease", "lease_id": "lease-1", "fencing_token": 0}));
        let refused = client.send(json!({"do": "arm.step"}));
        assert_eq!(refused["code"], -32602, "the lease is invalid: {refused}");
        assert!(!setup.latch_file().exists());

        let reason = format!("halt through {path}");
        let (reply, calls) =
            graph.calls_during(|| client.send(json!({"do": path, "reason": reason})));

        assert_this_estop_arrived(&reply, &calls, &reason, None);
        assert_eq!(read(&setup.latch_file()), format!("{reason}\n"));
        client.send(json!({"do": "clear_lease"}));
        assert_latched(&mut client);
        daemon.stop();
    }
}
