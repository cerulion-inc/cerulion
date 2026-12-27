// SPDX-License-Identifier: AGPL-3.0-only
//! The delivery-log flags of `cerulion ros2 run` / `cerulion ros2 launch`:
//! `--record-deliveries <DIR>` and `--replay-deliveries <LOG>`, leading
//! Cerulion flags staged as `CERULION_RMW_DELIVERY_LOG` / `CERULION_RMW_REPLAY`
//! for the child. Pinned: the split (both spellings, the forwarded remainder
//! verbatim, only LEADING tokens), every refusal and its exit code, the staged
//! env pair with an absolute path, the ambient-variable conflict, the
//! `--adopt-take` refusal still answering after a delivery flag, and the
//! operator notice.

#![cfg(unix)]

use std::path::{Path, PathBuf};

use cerulion_cli_engine::error::CliError;
use cerulion_cli_engine::ros2_cmd::{
    build_ros2_passthrough_plan_for_host, classify, delivery_child_env, delivery_notice,
    split_delivery_flags, DeliveryRequest, HostAbi, Ros2NativeVerb, DELIVERY_LOG_CHILD_ENV,
    EXIT_UNAVAILABLE, EXIT_USAGE, REPLAY_CHILD_ENV, REPLAY_INPUT_BAG_CHILD_ENV,
    REPLAY_MODE_CHILD_ENV, REPLAY_RECORD_OUT_CHILD_ENV, RMW_LIB_FILENAME, ROS2_PRELOAD_ENV,
};
use serial_test::serial;

fn args(list: &[&str]) -> Vec<std::ffi::OsString> {
    list.iter().map(std::ffi::OsString::from).collect()
}

fn env_value<'a, V: AsRef<std::ffi::OsStr>>(env: &'a [(String, V)], key: &str) -> Option<&'a str> {
    env.iter()
        .find(|(k, _)| k == key)
        .map(|(_, v)| v.as_ref().to_str().expect("a test-staged value is UTF-8"))
}

/// Panic-safe env override.
struct EnvVarGuard {
    key: &'static str,
    prior: Option<std::ffi::OsString>,
}

impl EnvVarGuard {
    fn set(key: &'static str, value: &str) -> Self {
        let prior = std::env::var_os(key);
        std::env::set_var(key, value);
        Self { key, prior }
    }
    fn unset(key: &'static str) -> Self {
        let prior = std::env::var_os(key);
        std::env::remove_var(key);
        Self { key, prior }
    }
}

impl Drop for EnvVarGuard {
    fn drop(&mut self) {
        match &self.prior {
            Some(v) => std::env::set_var(self.key, v),
            None => std::env::remove_var(self.key),
        }
    }
}

struct Fixture {
    root: tempfile::TempDir,
    lib_dir: PathBuf,
    ament_prefix: PathBuf,
}

fn fixture() -> Fixture {
    let root = tempfile::tempdir().expect("tempdir");
    let lib_dir = root.path().join("libs");
    std::fs::create_dir_all(&lib_dir).unwrap();
    std::fs::write(lib_dir.join(RMW_LIB_FILENAME), b"not a real so").unwrap();
    let ament_prefix = root.path().join("prefix");
    std::fs::create_dir_all(&ament_prefix).unwrap();
    Fixture {
        root,
        lib_dir,
        ament_prefix,
    }
}

fn usage_err(e: CliError) -> String {
    assert_eq!(
        classify(&e),
        EXIT_USAGE,
        "a delivery-flag refusal is usage (2): {e}"
    );
    e.to_string()
}

#[test]
fn leading_flags_are_split_in_both_spellings_and_the_rest_is_verbatim() {
    let (req, rest) = split_delivery_flags(
        Ros2NativeVerb::Run,
        &args(&[
            "--record-deliveries",
            "logs",
            "pkg",
            "exe",
            "--record-deliveries",
            "x",
        ]),
    )
    .unwrap();
    assert_eq!(req, Some(DeliveryRequest::Record("logs".into())));
    assert_eq!(
        rest,
        args(&["pkg", "exe", "--record-deliveries", "x"]),
        "only LEADING tokens"
    );
    let (req, rest) = split_delivery_flags(
        Ros2NativeVerb::Run,
        &args(&[
            "--replay-deliveries=/d/a.rdl.mcap",
            "pkg",
            "exe",
            "--ros-args",
        ]),
    )
    .unwrap();
    assert_eq!(req, Some(DeliveryRequest::Replay("/d/a.rdl.mcap".into())));
    assert_eq!(rest, args(&["pkg", "exe", "--ros-args"]));
    let (req, rest) =
        split_delivery_flags(Ros2NativeVerb::Launch, &args(&["f.launch.py"])).unwrap();
    assert_eq!(req, None);
    assert_eq!(rest, args(&["f.launch.py"]));
    let (req, _) = split_delivery_flags(
        Ros2NativeVerb::Launch,
        &args(&["--record-deliveries", "d", "f.launch.py"]),
    )
    .unwrap();
    assert_eq!(
        req,
        Some(DeliveryRequest::Record("d".into())),
        "launch records"
    );
}

#[test]
fn every_malformed_use_is_refused_as_usage() {
    for bad in [
        &["--record-deliveries"][..],
        &["--record-deliveries="],
        &["--record-deliveries", "--ros-args"],
        &["--replay-deliveries", "-x"],
    ] {
        let e = split_delivery_flags(Ros2NativeVerb::Run, &args(bad)).unwrap_err();
        assert!(usage_err(e).contains("needs a value"), "{bad:?}");
    }
    let e = split_delivery_flags(
        Ros2NativeVerb::Run,
        &args(&[
            "--record-deliveries",
            "a",
            "--replay-deliveries",
            "b",
            "pkg",
        ]),
    )
    .unwrap_err();
    assert!(usage_err(e).contains("exclude each other"));
    let e = split_delivery_flags(
        Ros2NativeVerb::Run,
        &args(&["--record-deliveries", "a", "--record-deliveries", "b"]),
    )
    .unwrap_err();
    assert!(usage_err(e).contains("exclude each other"));
    let e = split_delivery_flags(
        Ros2NativeVerb::Launch,
        &args(&["--replay-deliveries", "x.rdl.mcap", "f.launch.py"]),
    )
    .unwrap_err();
    let msg = usage_err(e);
    assert!(
        msg.contains("ONE process") && msg.contains("cerulion ros2 run"),
        "{msg}"
    );
}

#[test]
#[serial]
fn record_stages_an_absolute_directory_for_the_child() {
    let f = fixture();
    let _p = EnvVarGuard::unset(ROS2_PRELOAD_ENV);
    let _r = EnvVarGuard::unset(REPLAY_CHILD_ENV);
    let plan = build_ros2_passthrough_plan_for_host(
        Ros2NativeVerb::Run,
        &args(&[
            "--record-deliveries",
            "rel/logs",
            "demo_nodes_cpp",
            "talker",
        ]),
        &f.lib_dir,
        &f.ament_prefix,
        HostAbi::LINUX_GNU,
    )
    .expect("plan builds");
    assert_eq!(
        plan.args,
        args(&["run", "demo_nodes_cpp", "talker"]),
        "flag not forwarded"
    );
    let dir = env_value(&plan.env, DELIVERY_LOG_CHILD_ENV).expect("staged");
    assert!(Path::new(dir).is_absolute(), "{dir}");
    assert!(dir.ends_with("rel/logs"), "{dir}");
    assert_eq!(env_value(&plan.env, REPLAY_CHILD_ENV), None);
    let notice = delivery_notice(&plan).expect("a notice");
    assert!(
        notice.contains(dir) && notice.contains(".rdl.mcap"),
        "{notice}"
    );
}

#[test]
#[serial]
fn replay_stages_an_existing_log_and_refuses_a_missing_one() {
    let f = fixture();
    let _p = EnvVarGuard::unset(ROS2_PRELOAD_ENV);
    let _d = EnvVarGuard::unset(DELIVERY_LOG_CHILD_ENV);
    let log = f.root.path().join("talker-1.rdl.mcap");
    std::fs::write(&log, b"x").unwrap();
    let log_s = log.display().to_string();
    let plan = build_ros2_passthrough_plan_for_host(
        Ros2NativeVerb::Run,
        &args(&["--replay-deliveries", &log_s, "demo_nodes_cpp", "talker"]),
        &f.lib_dir,
        &f.ament_prefix,
        HostAbi::LINUX_GNU,
    )
    .expect("plan builds");
    assert_eq!(env_value(&plan.env, REPLAY_CHILD_ENV), Some(log_s.as_str()));
    let notice = delivery_notice(&plan).unwrap();
    assert!(
        notice.contains(&format!("{log_s}.verdict.json")),
        "{notice}"
    );

    let missing = f.root.path().join("absent.rdl.mcap").display().to_string();
    let e = build_ros2_passthrough_plan_for_host(
        Ros2NativeVerb::Run,
        &args(&["--replay-deliveries", &missing, "pkg", "exe"]),
        &f.lib_dir,
        &f.ament_prefix,
        HostAbi::LINUX_GNU,
    )
    .unwrap_err();
    assert!(usage_err(e).contains("is not a file"));
}

#[test]
#[serial]
fn an_ambient_value_of_the_other_variable_is_refused_before_anything_starts() {
    let f = fixture();
    let log = f.root.path().join("a.rdl.mcap");
    std::fs::write(&log, b"x").unwrap();
    {
        let _r = EnvVarGuard::set(REPLAY_CHILD_ENV, "/some/log");
        let e = delivery_child_env(&DeliveryRequest::Record("d".into())).unwrap_err();
        let msg = usage_err(e);
        assert!(msg.contains(REPLAY_CHILD_ENV), "{msg}");
    }
    {
        let _d = EnvVarGuard::set(DELIVERY_LOG_CHILD_ENV, "/some/dir");
        let e = delivery_child_env(&DeliveryRequest::Replay(log.clone())).unwrap_err();
        let msg = usage_err(e);
        assert!(msg.contains(DELIVERY_LOG_CHILD_ENV), "{msg}");
    }
    let _r = EnvVarGuard::unset(REPLAY_CHILD_ENV);
    let _d = EnvVarGuard::unset(DELIVERY_LOG_CHILD_ENV);
    assert!(delivery_child_env(&DeliveryRequest::Replay(log)).is_ok());
}

#[test]
#[serial]
fn adopt_take_after_a_delivery_flag_is_still_refused() {
    let f = fixture();
    let _p = EnvVarGuard::unset(ROS2_PRELOAD_ENV);
    let e = build_ros2_passthrough_plan_for_host(
        Ros2NativeVerb::Run,
        &args(&["--record-deliveries", "d", "--adopt-take", "pkg", "exe"]),
        &f.lib_dir,
        &f.ament_prefix,
        HostAbi::LINUX_GNU,
    )
    .unwrap_err();
    assert_eq!(classify(&e), EXIT_UNAVAILABLE, "{e}");
}

/// `OsString`s from raw bytes, for arguments that are not valid UTF-8.
fn raw_args(list: &[&[u8]]) -> Vec<std::ffi::OsString> {
    use std::os::unix::ffi::OsStringExt as _;
    list.iter()
        .map(|a| std::ffi::OsString::from_vec(a.to_vec()))
        .collect()
}

/// A path that is not valid UTF-8 is a path: both spellings keep its bytes,
/// and every forwarded token keeps its own.
#[test]
fn a_path_that_is_not_utf8_keeps_its_bytes_in_both_spellings() {
    for (spelled, verb) in [
        (
            raw_args(&[b"--record-deliveries", b"logs/caf\xE9", b"pkg", b"exe\xFF"]),
            Ros2NativeVerb::Launch,
        ),
        (
            raw_args(&[b"--record-deliveries=logs/caf\xE9", b"pkg", b"exe\xFF"]),
            Ros2NativeVerb::Run,
        ),
    ] {
        let (req, rest) = split_delivery_flags(verb, &spelled).unwrap();
        let dir = raw_args(&[b"logs/caf\xE9"]).remove(0);
        assert_eq!(
            req,
            Some(DeliveryRequest::Record(dir.into())),
            "{spelled:?}"
        );
        assert_eq!(rest, raw_args(&[b"pkg", b"exe\xFF"]), "{spelled:?}");
    }
    let (req, _) = split_delivery_flags(
        Ros2NativeVerb::Run,
        &raw_args(&[b"--replay-deliveries=\xFE.rdl.mcap", b"pkg"]),
    )
    .unwrap();
    assert_eq!(
        req,
        Some(DeliveryRequest::Replay(
            raw_args(&[b"\xFE.rdl.mcap"]).remove(0).into()
        ))
    );
}

/// The edges of the byte match: a value that starts with `-` is still the next
/// flag, and a token that only starts like a flag is forwarded.
#[test]
fn a_value_or_token_that_is_not_utf8_meets_the_same_rules_as_text() {
    let e = split_delivery_flags(
        Ros2NativeVerb::Run,
        &raw_args(&[b"--record-deliveries", b"-\xFF", b"pkg"]),
    )
    .unwrap_err();
    assert!(usage_err(e).contains("needs a value"));
    let spelled = raw_args(&[b"--record-deliveries\xFF=d", b"pkg"]);
    let (req, rest) = split_delivery_flags(Ros2NativeVerb::Run, &spelled).unwrap();
    assert_eq!(req, None);
    assert_eq!(rest, spelled, "not a delivery flag, so forwarded whole");
}

/// The plan forwards an argument that is not UTF-8 to `ros2` byte for byte and
/// stages the record directory for the child with its bytes, made absolute.
#[test]
#[serial]
fn the_plan_forwards_and_stages_bytes_that_are_not_utf8_as_given() {
    let f = fixture();
    let _p = EnvVarGuard::unset(ROS2_PRELOAD_ENV);
    let _r = EnvVarGuard::unset(REPLAY_CHILD_ENV);
    let dir = f.root.path().join(raw_args(&[b"caf\xE9"]).remove(0));
    let mut spelled = raw_args(&[b"--record-deliveries"]);
    spelled.push(dir.clone().into_os_string());
    spelled.extend(raw_args(&[
        b"demo_nodes_cpp",
        b"talker",
        b"--ros-args",
        b"\xFF",
    ]));
    let plan = build_ros2_passthrough_plan_for_host(
        Ros2NativeVerb::Run,
        &spelled,
        &f.lib_dir,
        &f.ament_prefix,
        HostAbi::LINUX_GNU,
    )
    .expect("plan builds");
    assert_eq!(
        plan.args,
        raw_args(&[b"run", b"demo_nodes_cpp", b"talker", b"--ros-args", b"\xFF"])
    );
    let staged = plan
        .env
        .iter()
        .find(|(k, _)| k == DELIVERY_LOG_CHILD_ENV)
        .map(|(_, v)| v.clone());
    assert_eq!(staged, Some(dir.into_os_string()));
}

#[test]
fn edit_and_verify_are_leading_modifiers_and_keep_path_bytes() {
    let flags = raw_args(&[
        b"--replay-deliveries=log\xFF.rdl.mcap",
        b"--edit",
        b"--input-bag",
        b"bytes\xFE.mcap",
        b"--record-out=out\xFD.mcap",
        b"pkg",
        b"exe",
        b"--verify",
        b"--ros-args",
        b"-p",
        b"gain:=2.0",
    ]);
    let (request, rest) = split_delivery_flags(Ros2NativeVerb::Run, &flags).unwrap();
    assert_eq!(
        request,
        Some(DeliveryRequest::Edit {
            log: raw_args(&[b"log\xFF.rdl.mcap"]).remove(0).into(),
            input_bag: Some(raw_args(&[b"bytes\xFE.mcap"]).remove(0).into()),
            record_out: Some(raw_args(&[b"out\xFD.mcap"]).remove(0).into()),
        })
    );
    assert_eq!(
        rest,
        raw_args(&[
            b"pkg",
            b"exe",
            b"--verify",
            b"--ros-args",
            b"-p",
            b"gain:=2.0"
        ])
    );
    let (verify, rest) = split_delivery_flags(
        Ros2NativeVerb::Run,
        &args(&[
            "--verify",
            "--replay-deliveries",
            "run.rdl.mcap",
            "pkg",
            "exe",
        ]),
    )
    .unwrap();
    assert_eq!(verify, Some(DeliveryRequest::Replay("run.rdl.mcap".into())));
    assert_eq!(rest, args(&["pkg", "exe"]));
    let (none, rest) = split_delivery_flags(
        Ros2NativeVerb::Run,
        &args(&["pkg", "exe", "--edit", "--input-bag=own"]),
    )
    .unwrap();
    assert_eq!(none, None);
    assert_eq!(rest, args(&["pkg", "exe", "--edit", "--input-bag=own"]));
}

#[test]
fn invalid_edit_combinations_fail_before_forwarding_arguments() {
    for (flags, contains) in [
        (&["--edit"][..], "require --replay-deliveries"),
        (&["--verify"], "require --replay-deliveries"),
        (
            &["--edit", "--record-deliveries=dest"],
            "require --replay-deliveries",
        ),
        (
            &["--replay-deliveries=log", "--edit", "--verify"],
            "mutually exclusive",
        ),
        (
            &["--replay-deliveries=log", "--edit", "--edit"],
            "only once",
        ),
        (
            &["--replay-deliveries=log", "--edit=on"],
            "does not take a value",
        ),
        (
            &["--replay-deliveries=log", "--input-bag=bag"],
            "require --edit",
        ),
        (
            &["--replay-deliveries=log", "--verify", "--record-out=bag"],
            "require --edit",
        ),
        (
            &[
                "--replay-deliveries=log",
                "--edit",
                "--input-bag",
                "--record-out=bag",
            ],
            "--input-bag needs a value",
        ),
        (
            &[
                "--replay-deliveries=log",
                "--edit",
                "--record-out=one",
                "--record-out=two",
            ],
            "--record-out may be given only once",
        ),
    ] {
        let error = split_delivery_flags(Ros2NativeVerb::Run, &args(flags)).unwrap_err();
        assert!(usage_err(error).contains(contains), "{flags:?}");
    }
    let e = split_delivery_flags(
        Ros2NativeVerb::Launch,
        &args(&["--edit", "--replay-deliveries=log", "pkg", "file.launch.py"]),
    )
    .unwrap_err();
    assert!(usage_err(e).contains("ONE process"));
}

#[test]
#[serial]
fn the_edit_plan_stages_absolute_paths_and_rejects_ambient_overrides() {
    let f = fixture();
    let _env = [
        ROS2_PRELOAD_ENV,
        DELIVERY_LOG_CHILD_ENV,
        REPLAY_CHILD_ENV,
        REPLAY_MODE_CHILD_ENV,
        REPLAY_INPUT_BAG_CHILD_ENV,
        REPLAY_RECORD_OUT_CHILD_ENV,
    ]
    .map(EnvVarGuard::unset);
    let log = f.root.path().join("a.rdl.mcap");
    std::fs::write(&log, b"delivery log test path").unwrap();
    let edit = args(&[
        "--replay-deliveries",
        log.to_str().unwrap(),
        "--edit",
        "--input-bag=rel/input.mcap",
        "--record-out=rel/output.mcap",
        "pkg",
        "exe",
    ]);
    let verify = args(&[
        "--replay-deliveries",
        log.to_str().unwrap(),
        "--verify",
        "pkg",
        "exe",
    ]);
    let plan = |verb, args: &[std::ffi::OsString]| {
        build_ros2_passthrough_plan_for_host(
            verb,
            args,
            &f.lib_dir,
            &f.ament_prefix,
            HostAbi::LINUX_GNU,
        )
    };
    let edited = plan(Ros2NativeVerb::Run, &edit).unwrap();
    assert_eq!(edited.args, args(&["run", "pkg", "exe"]));
    assert_eq!(env_value(&edited.env, REPLAY_MODE_CHILD_ENV), Some("edit"));
    assert_eq!(env_value(&edited.env, REPLAY_CHILD_ENV), log.to_str());
    for (key, tail) in [
        (REPLAY_INPUT_BAG_CHILD_ENV, "rel/input.mcap"),
        (REPLAY_RECORD_OUT_CHILD_ENV, "rel/output.mcap"),
    ] {
        let staged = Path::new(env_value(&edited.env, key).unwrap());
        assert!(
            staged.is_absolute() && staged.ends_with(tail),
            "{key}: {staged:?}"
        );
        assert!(!staged.exists());
    }
    let notice = delivery_notice(&edited).unwrap();
    assert!(notice.contains(".edit.json") && !notice.contains(".verdict.json"));
    let verified = plan(Ros2NativeVerb::Run, &verify).unwrap();
    assert!(delivery_notice(&verified)
        .unwrap()
        .contains(".verdict.json"));
    for (key, val) in [
        (REPLAY_MODE_CHILD_ENV, "verify"),
        (REPLAY_CHILD_ENV, "other.rdl.mcap"),
        (REPLAY_INPUT_BAG_CHILD_ENV, "other-input.mcap"),
        (REPLAY_RECORD_OUT_CHILD_ENV, "other-output.mcap"),
        (DELIVERY_LOG_CHILD_ENV, "records"),
    ] {
        let _v = EnvVarGuard::set(key, val);
        assert!(usage_err(plan(Ros2NativeVerb::Run, &edit).unwrap_err()).contains(key));
    }
    {
        let _mode = EnvVarGuard::set(REPLAY_MODE_CHILD_ENV, "edit");
        assert!(usage_err(plan(Ros2NativeVerb::Run, &verify).unwrap_err())
            .contains(REPLAY_MODE_CHILD_ENV));
        assert!(
            usage_err(plan(Ros2NativeVerb::Run, &args(&["pkg", "exe"])).unwrap_err())
                .contains(REPLAY_CHILD_ENV)
        );
        let _log = EnvVarGuard::set(REPLAY_CHILD_ENV, log.to_str().unwrap());
        assert!(usage_err(
            plan(Ros2NativeVerb::Launch, &args(&["pkg", "file.launch.py"])).unwrap_err()
        )
        .contains("ONE process"));
        let ambient = plan(Ros2NativeVerb::Run, &args(&["pkg", "exe"])).unwrap();
        assert_eq!(env_value(&ambient.env, REPLAY_MODE_CHILD_ENV), Some("edit"));
    }
}

#[test]
#[ignore]
fn exec_edit_fixture() {
    let Some(root) = std::env::var_os("CER_ROS2_EDIT_EXEC_FIXTURE") else {
        return;
    };
    let root = PathBuf::from(root);
    let plan = cerulion_cli_engine::ros2_cmd::Ros2Plan {
        program: "/bin/sh".into(),
        args: vec![root.join("ros2.sh").into(), root.clone().into()],
        env: vec![
            (REPLAY_MODE_CHILD_ENV.into(), "edit".into()),
            (REPLAY_CHILD_ENV.into(), root.join("input.rdl.mcap").into()),
        ],
        inspected: Vec::new(),
    };
    let code = cerulion_cli_engine::ros2_cmd::run_ros2(&plan).expect("edit run_ros2 succeeds");
    std::fs::write(root.join("supervisor.code"), code.to_string()).unwrap();
}

struct SupervisedFixture {
    child: std::process::Child,
    root: PathBuf,
}

impl SupervisedFixture {
    fn spawn(root: &Path, source: &str) -> Self {
        std::fs::write(root.join("ros2.sh"), source).unwrap();
        Self {
            child: std::process::Command::new(std::env::current_exe().unwrap())
                .args(["--ignored", "--exact", "exec_edit_fixture", "--nocapture"])
                .env("CER_ROS2_EDIT_EXEC_FIXTURE", root)
                .spawn()
                .unwrap(),
            root: root.to_path_buf(),
        }
    }

    fn exit_code(&mut self) -> i32 {
        let stop = std::time::Instant::now() + std::time::Duration::from_secs(8);
        loop {
            if let Some(status) = self.child.try_wait().unwrap() {
                assert!(
                    status.success(),
                    "supervisor fixture failed unexpectedly: {status:?}"
                );
                return std::fs::read_to_string(self.root.join("supervisor.code"))
                    .expect("supervisor.code written")
                    .trim()
                    .parse()
                    .unwrap();
            }
            assert!(
                std::time::Instant::now() < stop,
                "the edit supervisor did not exit"
            );
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
    }
}

impl Drop for SupervisedFixture {
    fn drop(&mut self) {
        if self.child.try_wait().is_ok_and(|s| s.is_none()) {
            // SAFETY: terminating our own test fixture child on drop.
            unsafe {
                libc::kill(self.child.id() as libc::pid_t, libc::SIGTERM);
            }
        }
        let _ = self.child.wait();
    }
}

#[test]
#[serial]
fn the_supervisor_keeps_the_exit_code_and_kills_surviving_group_members() {
    let temp = tempfile::tempdir().unwrap();
    let root = temp.path();
    let mut child = SupervisedFixture::spawn(
        root,
        r#"
sleep 600 &
child=$!
ps -o pgid= -p "$child" > "$1/group"
printf '%s %s\n' "$$" "$child" > "$1/ids"
exit 37
"#,
    );
    assert_eq!(child.exit_code(), 37);
    let ids = std::fs::read_to_string(root.join("ids")).unwrap();
    let (leader, member) = ids.trim().split_once(' ').unwrap();
    assert_eq!(
        std::fs::read_to_string(root.join("group")).unwrap().trim(),
        leader
    );
    // Returns as soon as the member is gone. The member sleeps for 600 s, so within the
    // deadline only the supervisor can have ended it.
    let stop = std::time::Instant::now() + std::time::Duration::from_secs(30);
    loop {
        let status = std::process::Command::new("ps")
            .args(["-p", member, "-o", "stat="])
            .output()
            .unwrap();
        if !status.status.success()
            || String::from_utf8_lossy(&status.stdout)
                .trim()
                .starts_with('Z')
        {
            break;
        }
        if std::time::Instant::now() >= stop {
            // SAFETY: ending the process this test's own fixture started.
            unsafe {
                libc::kill(member.parse().unwrap(), libc::SIGKILL);
            }
            panic!("the supervisor left its group member running");
        }
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
}

#[test]
#[serial]
fn the_supervisor_forwards_a_directed_shutdown_to_its_owned_group() {
    let temp = tempfile::tempdir().unwrap();
    let root = temp.path();
    let mut child = SupervisedFixture::spawn(
        root,
        r#"
trap 'printf stopped > "$1/stopped"; exit 42' TERM
printf waiting > "$1/ready"
while :; do sleep 1; done
"#,
    );
    // Starting the test binary, the supervisor and the shell takes as long as the runner
    // lets it. The deadline only stops a command that never starts.
    let stop = std::time::Instant::now() + std::time::Duration::from_secs(30);
    while !root.join("ready").is_file() {
        assert!(
            std::time::Instant::now() < stop,
            "the supervised command never started"
        );
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
    assert_eq!(
        unsafe { libc::kill(child.child.id() as libc::pid_t, libc::SIGTERM) },
        0
    );
    assert_eq!(child.exit_code(), 42);
    assert_eq!(
        std::fs::read_to_string(root.join("stopped")).unwrap(),
        "stopped"
    );
}

#[test]
#[serial]
fn the_supervisor_uses_the_current_report_and_propagates_capture_failure() {
    let temp = tempfile::tempdir().unwrap();
    let root = temp.path();
    std::fs::write(
        root.join("input.rdl.mcap.edit.json"),
        br#"{"status":"refused"}"#,
    )
    .unwrap();
    let mut stale = SupervisedFixture::spawn(
        root,
        r#"
printf '%s\n' '{"status":"refused"}' > "$1/other-report"
mv "$1/other-report" "$CERULION_RMW_REPLAY.edit.json"
exit 0
"#,
    );
    assert_eq!(stale.exit_code(), 0);
    let mut current = SupervisedFixture::spawn(
        root,
        r#"
printf '%s\n' '{"status":"capture_failed"}' > "$1/new-report"
mv "$1/new-report" "$CERULION_RMW_EDIT_STATUS_FILE"
exit 0
"#,
    );
    assert_eq!(current.exit_code(), 1);
    let mut complete_sigint = SupervisedFixture::spawn(
        root,
        r#"
printf '%s\n' '{"status":"complete"}' > "$1/done-report"
mv "$1/done-report" "$CERULION_RMW_EDIT_STATUS_FILE"
exit 130
"#,
    );
    assert_eq!(complete_sigint.exit_code(), 0);
    let mut killed = SupervisedFixture::spawn(root, "kill -9 $$");
    assert_eq!(killed.exit_code(), 128 + libc::SIGKILL);
}

#[test]
#[serial]
fn the_supervisor_preserves_inherited_sig_ign_on_sighup() {
    let temp = tempfile::tempdir().unwrap();
    let root = temp.path();
    let plan = cerulion_cli_engine::ros2_cmd::Ros2Plan {
        program: "/bin/sh".into(),
        args: vec![root.join("ros2.sh").into(), root.into()],
        env: vec![
            (REPLAY_MODE_CHILD_ENV.into(), "edit".into()),
            (REPLAY_CHILD_ENV.into(), root.join("input.rdl.mcap").into()),
        ],
        inspected: Vec::new(),
    };
    std::fs::write(
        root.join("ros2.sh"),
        "sleep 0.1\nkill -HUP $PPID 2>/dev/null || true\nsleep 0.1\nexit 0\n",
    )
    .unwrap();
    // SAFETY: install SIG_IGN on SIGHUP and restore the previous disposition after run_ros2.
    let prev = unsafe {
        let mut ign: libc::sigaction = std::mem::zeroed();
        ign.sa_sigaction = libc::SIG_IGN;
        libc::sigemptyset(&mut ign.sa_mask);
        let mut old: libc::sigaction = std::mem::zeroed();
        assert_eq!(libc::sigaction(libc::SIGHUP, &ign, &mut old), 0);
        old
    };
    let result = cerulion_cli_engine::ros2_cmd::run_ros2(&plan);
    // SAFETY: restoring the signal disposition saved immediately above.
    unsafe {
        assert_eq!(
            libc::sigaction(libc::SIGHUP, &prev, std::ptr::null_mut()),
            0
        );
    }
    assert_eq!(result.unwrap(), 0);
}

#[test]
#[serial]
fn flashback_options_reach_only_the_requested_child() {
    let f = fixture();
    let _p = EnvVarGuard::unset(ROS2_PRELOAD_ENV);
    let _r = EnvVarGuard::unset(REPLAY_CHILD_ENV);
    let _d = EnvVarGuard::unset(DELIVERY_LOG_CHILD_ENV);
    let _m = EnvVarGuard::unset(REPLAY_MODE_CHILD_ENV);
    let _i = EnvVarGuard::unset(REPLAY_INPUT_BAG_CHILD_ENV);
    let _o = EnvVarGuard::unset(REPLAY_RECORD_OUT_CHILD_ENV);
    let _a = EnvVarGuard::unset("CERULION_RMW_RESUME_AT");
    let _pr = EnvVarGuard::unset("CERULION_RMW_RESUME_PREROLL");
    let log = f.root.path().join("sample.rdl.mcap");
    std::fs::File::create(&log).unwrap();
    for (options, want) in [
        (
            vec!["--anchor-every=0.25", "--record-deliveries", "logs"],
            vec![("CERULION_RMW_ANCHOR_EVERY", "0.25")],
        ),
        (
            vec![
                "--replay-deliveries",
                log.to_str().unwrap(),
                "--preroll",
                "4",
                "--resume-at=anchor:2",
            ],
            vec![
                ("CERULION_RMW_RESUME_AT", "anchor:2"),
                ("CERULION_RMW_RESUME_PREROLL", "4"),
            ],
        ),
        (
            vec![
                "--resume-at",
                "-0.000000001",
                "--replay-deliveries",
                log.to_str().unwrap(),
            ],
            vec![("CERULION_RMW_RESUME_AT", "-0.000000001")],
        ),
    ] {
        let mut input = args(&options);
        input.extend(args(&["pkg", "exe"]));
        let p = build_ros2_passthrough_plan_for_host(
            Ros2NativeVerb::Run,
            &input,
            &f.lib_dir,
            &f.ament_prefix,
            HostAbi::LINUX_GNU,
        )
        .unwrap();
        assert_eq!(p.args, args(&["run", "pkg", "exe"]));
        for (k, v) in want {
            assert_eq!(env_value(&p.env, k), Some(v));
        }
    }
    {
        let _r = EnvVarGuard::set(REPLAY_CHILD_ENV, log.to_str().unwrap());
        let _at = EnvVarGuard::set("CERULION_RMW_RESUME_AT", "anchor:2");
        let _pr = EnvVarGuard::set("CERULION_RMW_RESUME_PREROLL", "4");
        let p = build_ros2_passthrough_plan_for_host(
            Ros2NativeVerb::Run,
            &args(&["pkg", "exe"]),
            &f.lib_dir,
            &f.ament_prefix,
            HostAbi::LINUX_GNU,
        )
        .expect("environment-only resume passes through when no delivery flags are given");
        assert_eq!(env_value(&p.env, REPLAY_CHILD_ENV), log.to_str());
        assert_eq!(
            env_value(&p.env, "CERULION_RMW_RESUME_AT"),
            Some("anchor:2")
        );
        assert_eq!(env_value(&p.env, "CERULION_RMW_RESUME_PREROLL"), Some("4"));
        let _edit = EnvVarGuard::set(REPLAY_MODE_CHILD_ENV, "edit");
        assert!(usage_err(
            build_ros2_passthrough_plan_for_host(
                Ros2NativeVerb::Run,
                &args(&["pkg", "exe"]),
                &f.lib_dir,
                &f.ament_prefix,
                HostAbi::LINUX_GNU,
            )
            .unwrap_err()
        )
        .contains("CERULION_RMW_RESUME_AT"));
    }
}

#[test]
fn flashback_options_refuse_conflicts_missing_modes_late_tokens_and_invalid_times() {
    use Ros2NativeVerb::{Launch, Run};
    for (verb, tokens, reason) in [
        (Run, &["--resume-at", "1"][..], "require --replay"),
        (Run, &["--preroll", "2"], "require --replay"),
        (
            Run,
            &["--record-deliveries", "d", "--resume-at", "2"],
            "require --replay",
        ),
        (
            Run,
            &["--replay-deliveries", "log", "--edit", "--resume-at", "2"],
            "cannot be combined with --edit",
        ),
        (
            Run,
            &["--replay-deliveries", "log", "--edit", "--preroll", "2"],
            "cannot be combined with --edit",
        ),
        (Run, &["--anchor-every", "1"], "requires --record"),
        (
            Run,
            &["--replay-deliveries", "log", "--anchor-every", "1"],
            "requires --record",
        ),
        (
            Run,
            &["--replay-deliveries", "log", "--preroll", "1"],
            "requires --resume-at",
        ),
        (
            Launch,
            &["--record-deliveries", "d", "--anchor-every", "1"],
            "requires cerulion ros2 run",
        ),
        (Launch, &["--resume-at", "1"], "requires cerulion ros2 run"),
        (Launch, &["--preroll", "2"], "requires cerulion ros2 run"),
        (
            Run,
            &["--record-deliveries", "d", "pkg", "--anchor-every=2"],
            "must precede",
        ),
        (
            Run,
            &["--replay-deliveries", "log", "pkg", "exe", "--preroll", "1"],
            "must precede",
        ),
        (
            Run,
            &[
                "--replay-deliveries",
                "log",
                "pkg",
                "exe",
                "--resume-at=anchor:0",
            ],
            "must precede",
        ),
        (Run, &["--preroll=-1"], "invalid"),
        (Run, &["--resume-at=anchor:-1"], "invalid"),
        (Run, &["--resume-at=NaN"], "invalid"),
        (Run, &["--anchor-every=0"], "invalid"),
        (Run, &["--anchor-every=9223372037"], "invalid"),
        (Run, &["--resume-at=0.0000000001"], "invalid"),
        (Run, &["--resume-at=1", "--resume-at=2"], "only once"),
        (Run, &["--resume-at"], "needs a value"),
    ] {
        let e = split_delivery_flags(verb, &args(tokens)).unwrap_err();
        assert!(usage_err(e).contains(reason), "{tokens:?}");
    }
    for tokens in [
        &["pkg", "exe", "--preroll", "3"][..],
        &["pkg", "--anchor-every=2"][..],
        &["pkg", "exe", "--resume-at=anchor:0"][..],
    ] {
        let (req, rest) = split_delivery_flags(Run, &args(tokens)).unwrap();
        assert_eq!(req, None);
        assert_eq!(rest, args(tokens));
    }
}
