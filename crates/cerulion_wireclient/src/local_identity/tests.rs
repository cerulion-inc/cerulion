// SPDX-License-Identifier: AGPL-3.0-only
use super::*;
use std::cell::RefCell;

const ACCOUNT: &str = "00112233-4455-4677-8899-aabbccddeeff";
const SEED: [u8; 32] = [0x33; 32];

fn fixture() -> tempfile::TempDir {
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(dir.path().join("auth.lock"), []).unwrap();
    std::fs::write(dir.path().join("desk.key"), SEED).unwrap();
    std::fs::write(
        dir.path().join("auth.json"),
        br#"{"account_id":"00112233-4455-4677-8899-aabbccddeeff","session_token":"expired","refresh_token":"refresh","expires_at_ns":0,"logged_in_ever":true}"#,
    )
    .unwrap();
    dir
}

#[test]
fn identity_only_never_opens_present_invalid_proof_and_returns_the_actual_key() {
    let dir = fixture();
    std::fs::write(dir.path().join("device.cert"), b"invalid leaf").unwrap();
    std::fs::write(dir.path().join("device-chain.json"), b"invalid chain").unwrap();
    let opened = RefCell::new(Vec::new());
    // All files are owned regular fixtures; observe real opens, not substituted reads.
    let open = |path: &Path| {
        opened
            .borrow_mut()
            .push(path.file_name().unwrap().to_owned());
        File::open(path)
    };
    let identity = load_identity(dir.path(), &dir.path().join("auth.lock"), &open).unwrap();
    assert_eq!(identity.auth_account_id(), ACCOUNT);
    assert_eq!(
        identity.account().0,
        [
            0x02, 0x1f, 0x0a, 0x00, 0x68, 0x66, 0xfd, 0xe5, 0x25, 0x6f, 0x57, 0xcf, 0xad, 0x02,
            0xa0, 0x22, 0xfa, 0xe9, 0xe8, 0xe4, 0x73, 0xa6, 0xe4, 0xd3, 0xa4, 0x71, 0xf1, 0xf4,
            0xbd, 0x83, 0xe9, 0x17,
        ]
    );
    assert_eq!(identity.seed(), &SEED);
    assert_eq!(
        identity.device_key(),
        DeviceIdentity::from_seed(&SEED).public_key()
    );
    assert_eq!(
        *opened.borrow(),
        ["auth.lock", "auth.json", "desk.key"].map(std::ffi::OsString::from)
    );
    assert_eq!(
        load_with_proof(dir.path(), &dir.path().join("auth.lock"), &open).err(),
        Some(SnapshotError::InvalidCertificate)
    );
    let lock = File::open(dir.path().join("auth.lock")).unwrap();
    lock.lock().unwrap();
    assert_eq!(
        load_identity(dir.path(), &dir.path().join("auth.lock"), &open).err(),
        Some(SnapshotError::Busy)
    );
    lock.unlock().unwrap();
}

#[cfg(unix)]
#[test]
fn load_identity_and_proof_unlock_before_drop_even_when_fd_is_duplicated() {
    let dir = fixture();
    let lock_path = dir.path().join("auth.lock");
    let inherited = RefCell::new(Vec::new());
    // Cloning the opened lock descriptor models a concurrent thread calling
    // fork() while the shared flock is held and before the child execs.
    let open = |path: &Path| {
        let file = File::open(path)?;
        if path == lock_path {
            inherited.borrow_mut().push(file.try_clone()?);
        }
        Ok(file)
    };
    let _ = load_identity(dir.path(), &lock_path, &open).unwrap();
    let _ = load_with_proof(dir.path(), &lock_path, &open).unwrap();
    assert_eq!(inherited.borrow().len(), 2);

    // Even while both duplicated fds remain open, an exclusive try_lock must
    // succeed immediately because SharedLockGuard unlocks explicitly on drop.
    let exclusive = File::open(&lock_path).unwrap();
    exclusive
        .try_lock()
        .expect("shared lock must be released on drop even if a dup fd is still open");
    exclusive.unlock().unwrap();
}

#[test]
fn explicit_lock_path_and_identity_changes_are_observed_without_creating_state() {
    let dir = fixture();
    let missing_lock = dir.path().join("missing.lock");
    assert_eq!(
        load_identity(dir.path(), &missing_lock, &|path| File::open(path)).err(),
        Some(SnapshotError::Lock(LoginProblem::Missing))
    );
    assert!(!missing_lock.exists());
    let lock = dir.path().join("auth.lock");
    std::fs::write(dir.path().join("desk.key"), [0x44; 32]).unwrap();
    let changed = load_identity(dir.path(), &lock, &|path| File::open(path)).unwrap();
    assert_eq!(changed.seed(), &[0x44; 32]);
    assert_ne!(
        changed.device_key(),
        DeviceIdentity::from_seed(&SEED).public_key()
    );
    std::fs::remove_file(dir.path().join("auth.json")).unwrap();
    assert_eq!(
        load_identity(dir.path(), &lock, &|path| File::open(path)).err(),
        Some(SnapshotError::Auth(LoginProblem::Missing))
    );
    assert!(!dir.path().join("auth.json").exists());
}

#[test]
fn session_presence_distinguishes_empty_logout_from_expired_credentials() {
    let dir = fixture();
    let lock = dir.path().join("auth.lock");
    let auth_path = dir.path().join("auth.json");
    let open = |path: &Path| File::open(path);
    let expired = load_identity(dir.path(), &lock, &open).unwrap();
    assert!(expired.session_present(), "expiry is not logout");
    let prior = load_with_proof(dir.path(), &lock, &open).unwrap();
    assert!(prior.session_present());
    let logout = br#"{"account_id":"00112233-4455-4677-8899-aabbccddeeff","session_token":"","refresh_token":"","expires_at_ns":0,"logged_in_ever":true}"#;
    std::fs::write(&auth_path, logout).unwrap();
    let signed_out = load_identity(dir.path(), &lock, &open).unwrap();
    assert!(!signed_out.session_present());
    assert_eq!(signed_out.account(), expired.account());
    assert_eq!(signed_out.device_key(), expired.device_key());
    assert_eq!(signed_out.seed(), expired.seed());
    let full = load_with_proof(dir.path(), &lock, &open).unwrap();
    assert!(!full.session_present());
    // Netd's prior-login/stamp semantics do not acquire a new token prerequisite.
    assert_eq!(decode_login_identity(logout).unwrap(), ACCOUNT);
    assert_eq!(read_identity_at(&auth_path, &open).unwrap(), ACCOUNT);
    assert!(full.stamp() == prior.stamp());
    // Writers which remove credential fields at logout remain a typed refusal.
    std::fs::write(
        &auth_path,
        br#"{"account_id":"00112233-4455-4677-8899-aabbccddeeff","logged_in_ever":true}"#,
    )
    .unwrap();
    assert_eq!(
        load_identity(dir.path(), &lock, &open).err(),
        Some(SnapshotError::Auth(LoginProblem::Malformed))
    );
}

#[test]
fn locked_identity_reader_reconciles_pending_rotation_read_only() {
    let dir = fixture();
    let lock = dir.path().join("auth.lock");
    let open = |path: &Path| File::open(path);
    let identity_dir = dir.path().join("identity");
    std::fs::create_dir_all(&identity_dir).unwrap();
    let new_seed = [0x99u8; 32];

    // Crash mid-prepared: device.key already holds the uncommitted new key while
    // desk.key and device.key.bak hold the old SEED.
    std::fs::write(identity_dir.join("device.key.bak"), SEED).unwrap();
    std::fs::write(identity_dir.join("device.key.rotation"), b"prepared\n").unwrap();
    std::fs::write(identity_dir.join("device.key"), new_seed).unwrap();

    let during_prepared = load_identity(dir.path(), &lock, &open).unwrap();
    assert_eq!(during_prepared.seed(), &SEED);
    assert_eq!(
        std::fs::read(identity_dir.join("device.key")).unwrap(),
        new_seed
    );
    assert!(identity_dir.join("device.key.bak").exists());
    assert!(identity_dir.join("device.key.rotation").exists());

    // Once replaced, the reader observes new_seed without mutating disk.
    std::fs::write(dir.path().join("desk.key"), new_seed).unwrap();
    std::fs::write(identity_dir.join("device.key.rotation"), b"replaced\n").unwrap();
    let during_replaced = load_identity(dir.path(), &lock, &open).unwrap();
    assert_eq!(during_replaced.seed(), &new_seed);
    assert!(identity_dir.join("device.key.bak").exists());
    assert!(identity_dir.join("device.key.rotation").exists());
}

#[test]
fn locked_identity_reader_rejects_oversized_pending_rotation_marker_and_backup() {
    let dir = fixture();
    let lock = dir.path().join("auth.lock");
    let open = |path: &Path| File::open(path);
    let identity_dir = dir.path().join("identity");
    std::fs::create_dir_all(&identity_dir).unwrap();

    // Oversized rotation marker (> 64 bytes) is rejected cleanly.
    std::fs::write(identity_dir.join("device.key.bak"), SEED).unwrap();
    std::fs::write(identity_dir.join("device.key.rotation"), vec![b'a'; 65]).unwrap();
    assert_eq!(
        load_identity(dir.path(), &lock, &open).err(),
        Some(SnapshotError::Key(LoginProblem::TooLarge))
    );

    // Oversized backup key (> 32 bytes) is rejected cleanly.
    std::fs::write(identity_dir.join("device.key.rotation"), b"prepared\n").unwrap();
    std::fs::write(identity_dir.join("device.key.bak"), vec![0x11u8; 33]).unwrap();
    assert_eq!(
        load_identity(dir.path(), &lock, &open).err(),
        Some(SnapshotError::Key(LoginProblem::TooLarge))
    );
}

#[cfg(unix)]
#[test]
fn locked_identity_reader_rejects_fifo_pending_rotation_files_without_hanging() {
    use std::os::unix::fs::OpenOptionsExt as _;
    #[cfg(any(
        target_os = "macos",
        target_os = "ios",
        target_os = "freebsd",
        target_os = "openbsd",
        target_os = "netbsd",
        target_os = "dragonfly",
    ))]
    const O_NONBLOCK: i32 = 0x0004;
    #[cfg(target_os = "linux")]
    const O_NONBLOCK: i32 = 0x0800;

    let open = |path: &Path| {
        std::fs::OpenOptions::new()
            .read(true)
            .custom_flags(O_NONBLOCK)
            .open(path)
    };

    // FIFO at device.key.rotation must fail immediately as NotRegular.
    let dir1 = fixture();
    let lock1 = dir1.path().join("auth.lock");
    let id1 = dir1.path().join("identity");
    std::fs::create_dir_all(&id1).unwrap();
    std::fs::write(id1.join("device.key.bak"), SEED).unwrap();
    let marker_fifo = id1.join("device.key.rotation");
    let status = std::process::Command::new("mkfifo")
        .arg(&marker_fifo)
        .status()
        .expect("spawn mkfifo");
    assert!(status.success());
    assert_eq!(
        load_identity(dir1.path(), &lock1, &open).err(),
        Some(SnapshotError::Key(LoginProblem::NotRegular))
    );

    // FIFO at device.key.bak must fail immediately as NotRegular.
    let dir2 = fixture();
    let lock2 = dir2.path().join("auth.lock");
    let id2 = dir2.path().join("identity");
    std::fs::create_dir_all(&id2).unwrap();
    std::fs::write(id2.join("device.key.rotation"), b"prepared\n").unwrap();
    let backup_fifo = id2.join("device.key.bak");
    let status = std::process::Command::new("mkfifo")
        .arg(&backup_fifo)
        .status()
        .expect("spawn mkfifo");
    assert!(status.success());
    assert_eq!(
        load_identity(dir2.path(), &lock2, &open).err(),
        Some(SnapshotError::Key(LoginProblem::NotRegular))
    );
}
