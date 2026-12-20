// SPDX-License-Identifier: AGPL-3.0-only
use std::collections::{BTreeMap, BTreeSet};
use std::fs::DirBuilder;
use std::io::{self, Read};
use std::os::unix::fs::DirBuilderExt;
use std::os::unix::net::{UnixListener, UnixStream};
use std::os::unix::process::CommandExt;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, SyncSender};
use std::time::{Duration, Instant};

use cerulion_core::graph_replay::{
    self as wire, Command as Instruction, Emission, Event, Recording,
};
use cerulion_core::resim_slots::ResimSlot;

use super::schedule::Step;
use crate::graph_cmd::{ChildGuard, ChildPoll};

const START: Duration = Duration::from_secs(15);
const TURN: Duration = Duration::from_secs(5);
const POLL: Duration = Duration::from_millis(10);

pub(super) struct PrivateDir(pub PathBuf);

impl PrivateDir {
    pub fn new(parent: &Path) -> io::Result<Self> {
        let mut random = [0; 12];
        getrandom::fill(&mut random).map_err(io::Error::other)?;
        let name = format!("cgr-{}", hex::encode(random));
        let path = parent.join(name);
        DirBuilder::new().mode(0o700).create(&path)?;
        Ok(Self(path))
    }
}

impl Drop for PrivateDir {
    fn drop(&mut self) {
        if let Err(error) = std::fs::remove_dir_all(&self.0) {
            tracing::warn!(error = %error, "could not remove private graph replay directory");
        }
    }
}

struct Peer {
    child: ChildGuard,
    pid: u32,
    cookie: String,
    listener: Option<UnixListener>,
    commands: Option<SyncSender<Instruction>>,
    socket: Option<UnixStream>,
    recording: Option<Recording>,
    admitted: bool,
    awaiting_topics: BTreeSet<String>,
    finished: bool,
    exited: bool,
}

enum Receipt {
    Registration { pid: u32, recording: Recording },
    Event(Event),
}

type Notice = (String, io::Result<Receipt>);

pub(super) struct Supervisor<'a> {
    peers: BTreeMap<String, Peer>,
    tx: SyncSender<Notice>,
    rx: Receiver<Notice>,
    sockets: PrivateDir,
    running: &'a AtomicBool,
    last: String,
}

impl<'a> Supervisor<'a> {
    pub fn new(running: &'a AtomicBool) -> io::Result<Self> {
        let (tx, rx) = mpsc::sync_channel(16);
        Ok(Self {
            peers: BTreeMap::new(),
            tx,
            rx,
            sockets: PrivateDir::new(&std::env::temp_dir())?,
            running,
            last: "startup".into(),
        })
    }

    pub fn spawn(
        &mut self,
        id: String,
        mut cmd: Command,
        lease: &ResimSlot,
        resume: Option<u64>,
    ) -> Result<(), String> {
        let path = self.sockets.0.join(self.peers.len().to_string());
        let listener = UnixListener::bind(&path)
            .map_err(|e| format!("cannot bind graph socket for {id}: {e}"))?;
        listener.set_nonblocking(true).map_err(|e| e.to_string())?;
        let mut random = [0; 32];
        getrandom::fill(&mut random).map_err(|e| e.to_string())?;
        let cookie = hex::encode(random);
        cmd.env(wire::COOKIE_ENV, &cookie)
            .env(wire::SOCKET_ENV, path)
            .env(wire::SLOT_ENV, lease.slot.to_string())
            .env_remove(wire::RESUME_ENV)
            .env("CERULION_NETWORK", "off")
            .stdin(Stdio::from(
                lease.lock_file().try_clone().map_err(|e| e.to_string())?,
            ))
            .process_group(0);
        if let Some(t) = resume {
            cmd.env(wire::RESUME_ENV, t.to_string());
        }
        crate::child_signals::make_sigint_deliverable(&mut cmd);
        let child = cmd
            .spawn()
            .map_err(|e| format!("cannot start graph process {id}: {e}"))?;
        let pid = child.id();
        self.peers.insert(
            id.clone(),
            Peer {
                child: ChildGuard::new_group_leader(child, id),
                pid,
                cookie,
                listener: Some(listener),
                commands: None,
                socket: None,
                recording: None,
                admitted: false,
                awaiting_topics: BTreeSet::new(),
                finished: false,
                exited: false,
            },
        );
        Ok(())
    }

    fn poll(&mut self, finishing: bool) -> Result<(), String> {
        if !self.running.load(Ordering::Acquire) {
            return Err("graph replay interrupted".into());
        }
        for (id, peer) in &mut self.peers {
            if !peer.exited {
                match peer.child.try_status_reaping_group() {
                    ChildPoll::Running => (),
                    ChildPoll::Exited(s) if finishing && s.success() => peer.exited = true,
                    ChildPoll::Exited(s) => return Err(format!("graph process {id} exited ({s})")),
                    ChildPoll::Lost => return Err(format!("lost graph process {id}")),
                }
            }
            let Some(listener) = &peer.listener else {
                continue;
            };
            let (socket, _) = match listener.accept() {
                Ok(s) => s,
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => continue,
                Err(e) => return Err(format!("cannot admit graph process {id}: {e}")),
            };
            #[cfg(target_os = "linux")]
            if rustix::net::sockopt::socket_peercred(&socket)
                .map_err(|e| e.to_string())?
                .pid
                .as_raw_pid() as u32
                != peer.pid
            {
                return Err(format!("unexpected control peer for process {id}"));
            }
            let cookie = peer.cookie.clone();
            // BSD sockets inherit the listener's nonblocking flag on accept.
            // The supervisor polls the listener; its dedicated I/O threads block.
            socket.set_nonblocking(false).map_err(|e| e.to_string())?;
            socket
                .set_write_timeout(Some(TURN))
                .map_err(|e| e.to_string())?;
            let reader = socket.try_clone().map_err(|e| e.to_string())?;
            let (commands, instructions) = mpsc::sync_channel(1);
            let mut writer = socket.try_clone().map_err(|e| e.to_string())?;
            peer.socket = Some(socket);
            let errors = self.tx.clone();
            let target = id.clone();
            std::thread::Builder::new()
                .name("replay-grants".into())
                .spawn(move || {
                    while let Ok(cmd) = instructions.recv() {
                        if let Err(err) = wire::send(&mut writer, &cmd) {
                            let _ = errors.send((target.clone(), Err(err)));
                            break;
                        }
                    }
                })
                .map_err(|e| e.to_string())?;
            peer.commands = Some(commands);
            peer.listener = None;
            let tx = self.tx.clone();
            let worker = id.clone();
            std::thread::Builder::new()
                .name("replay-receipts".into())
                .spawn(move || read_receipts(reader, worker, cookie, tx))
                .map_err(|e| e.to_string())?;
        }
        Ok(())
    }

    fn notice(
        &mut self,
        deadline: Instant,
        finishing: bool,
        waiting_for: &str,
    ) -> Result<Option<(String, Event)>, String> {
        self.poll(finishing)?;
        let left = deadline
            .checked_duration_since(Instant::now())
            .ok_or_else(|| format!("quiescence deadline expired waiting for {waiting_for}"))?;
        let (id, e) = match self.rx.recv_timeout(POLL.min(left)) {
            Ok(v) => v,
            Err(mpsc::RecvTimeoutError::Timeout) => return Ok(None),
            Err(e) => return Err(e.to_string()),
        };
        let event = e.map_err(|err| format!("graph process {id} disconnected: {err}"))?;
        let peer = self.peers.get_mut(&id).ok_or("unknown graph participant")?;
        match event {
            Receipt::Registration { pid, recording } if pid == peer.pid && !peer.admitted => {
                peer.admitted = true;
                peer.awaiting_topics = recording
                    .endpoints
                    .iter()
                    .filter(|endpoint| !endpoint.publisher)
                    .map(|endpoint| endpoint.topic.clone())
                    .collect();
                peer.recording = Some(recording);
                Ok(None)
            }
            Receipt::Registration { .. } | Receipt::Event(Event::Hello { .. }) => {
                Err(format!("invalid or repeated graph registration for {id}"))
            }
            Receipt::Event(Event::Parked { topics }) if peer.admitted => {
                for topic in topics {
                    peer.awaiting_topics.remove(&topic);
                }
                Ok(None)
            }
            Receipt::Event(Event::Failed { reason }) => {
                Err(format!("graph process {id}: {reason}"))
            }
            Receipt::Event(event) => Ok(Some((id, event))),
        }
    }

    pub fn ready(&mut self) -> Result<BTreeMap<String, Recording>, String> {
        let deadline = Instant::now() + START;
        loop {
            let mut pending = Vec::new();
            for (id, peer) in &self.peers {
                if !peer.admitted {
                    pending.push(format!("{id} registration"));
                } else {
                    pending.extend(
                        peer.awaiting_topics
                            .iter()
                            .map(|topic| format!("{id} {topic}")),
                    );
                }
            }
            if pending.is_empty() {
                break;
            }
            if let Some((id, _)) = self.notice(deadline, false, &pending.join(", "))? {
                return Err(format!("unexpected startup receipt from {id}"));
            }
        }
        Ok(self
            .peers
            .iter_mut()
            .map(|(id, p)| {
                (
                    id.clone(),
                    p.recording.take().expect("all participants registered"),
                )
            })
            .collect())
    }

    fn write(&mut self, id: &str, cmd: Instruction) -> Result<(), String> {
        let commands = self
            .peers
            .get(id)
            .and_then(|p| p.commands.as_ref())
            .ok_or_else(|| format!("graph process {id} has no control socket"))?;
        commands
            .try_send(cmd)
            .map_err(|e| format!("cannot grant graph process {id}: {e}"))
    }

    pub fn turn(&mut self, id: &str, step: Step<'_>) -> Result<Vec<Emission>, String> {
        let (cmd, context) = match step {
            Step::Grant(g) => (
                Instruction::Grant(g.clone()),
                format!(
                    "process {id}, topic {}, epoch {}, grant {}",
                    g.endpoint, g.epoch, g.id
                ),
            ),
            Step::Restore(k) => (
                Instruction::Restore { anchor_k: k },
                format!("process {id}, restore anchor {k}"),
            ),
        };
        let deadline = Instant::now() + TURN;
        let (grant_id, anchor) = match &cmd {
            Instruction::Grant(g) => (Some(g.id), None),
            Instruction::Restore { anchor_k } => (None, Some(*anchor_k)),
            Instruction::Finish => unreachable!(),
        };
        self.write(id, cmd)?;
        let outputs = loop {
            if let Some((worker, event)) = self
                .notice(deadline, false, "callback completion")
                .map_err(|e| format!("{context}, last completed {}: {e}", self.last))?
            {
                match event {
                    Event::Complete {
                        id: receipt,
                        outputs,
                    } if worker == id && Some(receipt) == grant_id => break outputs,
                    Event::Restored { anchor_k: k } if worker == id && Some(k) == anchor => {
                        break Vec::new()
                    }
                    _ => return Err(format!("unexpected receipt from {worker} for {context}")),
                }
            }
        };
        self.last = context;
        Ok(outputs)
    }

    pub fn finish(&mut self) -> Result<(), String> {
        let deadline = Instant::now() + TURN;
        for id in self.peers.keys().cloned().collect::<Vec<_>>() {
            self.write(&id, Instruction::Finish)?;
        }
        while self.peers.values().any(|p| !p.finished || !p.exited) {
            let pending = self
                .peers
                .iter()
                .filter(|(_, p)| !p.finished || !p.exited)
                .map(|(id, _)| id.as_str())
                .collect::<Vec<_>>()
                .join(", ");
            if let Some((id, event)) = self
                .notice(deadline, true, "worker exit")
                .map_err(|e| format!("shutdown ({pending}): {e}"))?
            {
                let p = self
                    .peers
                    .get_mut(&id)
                    .expect("received from a known process");
                if !matches!(event, Event::Finished) || p.finished {
                    return Err(format!("unexpected shutdown receipt from {id}"));
                }
                p.finished = true;
            }
        }
        Ok(())
    }
}
fn read_receipts(mut reader: UnixStream, id: String, cookie: String, tx: SyncSender<Notice>) {
    let mut preface = [0; 64];
    if reader.read_exact(&mut preface).is_err() || preface.as_slice() != cookie.as_bytes() {
        let _ = tx.send((
            id,
            Err(io::Error::other("invalid graph participant admission")),
        ));
        return;
    }
    let mut reader = io::BufReader::new(reader);
    let mut registered = false;
    loop {
        let result = wire::recv(&mut reader).and_then(|event| match event {
            Event::Hello { pid } if !registered => {
                registered = true;
                wire::recv_registration(&mut reader)
                    .map(|recording| Receipt::Registration { pid, recording })
            }
            other => Ok(Receipt::Event(other)),
        });
        let ended = matches!(
            result,
            Err(_) | Ok(Receipt::Event(Event::Finished | Event::Failed { .. }))
        );
        if tx.send((id.clone(), result)).is_err() || ended {
            return;
        }
    }
}

impl Drop for Supervisor<'_> {
    fn drop(&mut self) {
        for p in self.peers.values_mut() {
            if let Some(socket) = &p.socket {
                let _ = socket.shutdown(std::net::Shutdown::Both);
            }
            p.child.kill_group_and_reap();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cerulion_core::graph_replay::{RecordedEndpoint, RecordedTake};
    use cerulion_core::resim_slots::claim_resim_slot;

    const PARKED: &str = "CERULION_TEST_GRAPH_PARKED";

    #[test]
    #[ignore = "child for the graph registration test"]
    fn registration_worker() {
        let mut socket = wire::connect().unwrap();
        let endpoint = |name: &str, publisher| RecordedEndpoint {
            topic: name.into(),
            publisher,
            schema_hash: 7,
        };
        wire::send_registration(
            &mut socket,
            Recording {
                endpoints: vec![
                    endpoint("/active", false),
                    endpoint("/previously_idle", false),
                    endpoint("/out", true),
                ],
                takes: vec![RecordedTake {
                    source_ts: 1,
                    received_ts: 2,
                    writer_token: None,
                    k: 3,
                    topic: "/active".into(),
                    seq: 0,
                    body: vec![8],
                    epoch: 1,
                    writer: [1; 16],
                }],
                ..Recording::default()
            },
        )
        .unwrap();
        wire::send(
            &mut socket,
            &Event::Parked {
                topics: vec!["/active".into()],
            },
        )
        .unwrap();
        let last = if std::env::var(PARKED).unwrap() == "all" {
            Event::Parked {
                topics: vec!["/previously_idle".into()],
            }
        } else {
            Event::Failed {
                reason: "missing reader /previously_idle".into(),
            }
        };
        wire::send(&mut socket, &last).unwrap();
        if matches!(
            wire::recv::<_, Instruction>(&mut socket),
            Ok(Instruction::Finish)
        ) {
            wire::send(&mut socket, &Event::Finished).unwrap();
        }
    }

    #[test]
    fn a_subscriber_without_recorded_takes_must_park_before_rederived_work() {
        let dir = tempfile::tempdir().unwrap();
        let lease = claim_resim_slot(dir.path(), 1, |_| Ok(()))
            .unwrap()
            .share_with_workers();
        let running = AtomicBool::new(true);
        for parked in ["active", "all"] {
            let mut worker = Command::new(std::env::current_exe().unwrap());
            worker
                .args([
                    "--exact",
                    "ros2_resim::control::tests::registration_worker",
                    "--ignored",
                ])
                .env(PARKED, parked)
                .stdout(Stdio::null());
            let mut supervisor = Supervisor::new(&running).unwrap();
            supervisor
                .spawn("receiver".into(), worker, &lease, None)
                .unwrap();
            let result = supervisor.ready();
            if parked == "all" {
                assert_eq!(result.unwrap()["receiver"].takes.len(), 1);
                supervisor.finish().unwrap();
            } else {
                let error = result.unwrap_err();
                assert!(error.contains("missing reader /previously_idle"), "{error}");
            }
        }
    }
}
