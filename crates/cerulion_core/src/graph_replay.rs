// SPDX-License-Identifier: AGPL-3.0-only
//! Private protocol between an offline replay supervisor and its graph workers.

use std::fs::{File, OpenOptions};
use std::io::{self, Read, Write};
use std::os::fd::AsFd;
use std::os::unix::fs::{MetadataExt, OpenOptionsExt};
use std::os::unix::net::UnixStream;
use std::path::Path;
use std::sync::{Arc, OnceLock};

use iceoryx2::config::Config;
use serde::{de::DeserializeOwned, Deserialize, Serialize};

use crate::resim_slots::{
    current_euid, resim_ix_config, resim_namespace_prefix, resim_slot_lock_dir,
    verify_resim_transport_prefix, RESIM_NAMESPACE_SLOTS,
};
use crate::transport::{TransportConfig, TransportManager};

/// Path to the private control socket for one participant.
pub const SOCKET_ENV: &str = "CERULION_INTERNAL_GRAPH_REPLAY_SOCKET";
/// Private per-process socket admission cookie supplied by the supervisor.
pub const COOKIE_ENV: &str = "CERULION_INTERNAL_GRAPH_REPLAY_COOKIE";
/// Slot number identifying the lease inherited on standard input.
pub const SLOT_ENV: &str = "CERULION_INTERNAL_GRAPH_REPLAY_SLOT";
/// Requested graph cut in nanoseconds of ROS time.
pub const RESUME_ENV: &str = "CERULION_INTERNAL_GRAPH_REPLAY_RESUME_NS";
/// Maximum serialized length of one control packet.
pub const MAX_PACKET: usize = 64 * 1024 * 1024;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
/// How an edit maps actual emissions to downstream deliveries.
pub enum Schedule {
    /// Reuse the recorded consumer slots.
    Pinned,
    /// Schedule new turns for extra emissions.
    Rederive,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
/// Per-process evidence used to construct the global schedule.
pub struct Recording {
    /// Restoration and pre-roll requirements, if resuming.
    pub cut: Option<RecordedCut>,
    /// Recorded subscription and publisher declarations.
    pub endpoints: Vec<RecordedEndpoint>,
    /// Consumed frames in local record order.
    pub takes: Vec<RecordedTake>,
    /// Recorded publishes or actual emissions, in publication order.
    pub outputs: Vec<RecordedOutput>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
/// Process-local Flashback plan at the common graph cut.
pub struct RecordedCut {
    /// Original recording index of the state anchor.
    pub anchor_k: Option<u64>,
    /// Index at which historical pre-roll starts.
    pub pre_k: u64,
    /// First local record in the edited suffix.
    pub open_k: u64,
    /// Earlier retained inputs needed before opening the suffix.
    pub prime_takes: Vec<u64>,
    /// First pre-roll index requiring observed output convergence.
    pub verify_from_k: Option<u64>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
/// A unique publisher or subscription within one graph participant.
pub struct RecordedEndpoint {
    /// Fully qualified transport topic.
    pub topic: String,
    /// True for a publisher, false for a subscription.
    pub publisher: bool,
    /// Wire schema expected on this endpoint.
    pub schema_hash: u64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
/// One successful take in the original process.
pub struct RecordedTake {
    /// Source timestamp reported to the recorded consumer, or virtual time for a new turn.
    pub source_ts: i64,
    /// Receive timestamp reported to the recorded consumer, or virtual time for a new turn.
    pub received_ts: i64,
    /// Native read-outcome writer token when the trace lacks a full port ID.
    pub writer_token: Option<u64>,
    /// Local recording index; never a global ordering key.
    pub k: u64,
    /// Fully qualified transport topic.
    pub topic: String,
    /// Transmitted sequence of the recorded sample.
    pub seq: u32,
    /// Payload body excluding the wire header.
    pub body: Vec<u8>,
    /// Virtual ROS time in nanoseconds.
    pub epoch: u64,
    /// Recorded publisher port identity, in little-endian byte order.
    pub writer: [u8; 16],
}

#[derive(Clone, Debug, Serialize, Deserialize)]
/// One successful publish caused by a recorded callback.
pub struct RecordedOutput {
    /// Fully qualified transport topic.
    pub topic: String,
    /// Local take index for the callback that emitted this frame.
    pub cause: u64,
    /// Position among emissions on this publisher during this callback.
    pub ordinal: u32,
    /// Transmitted sequence of the recorded sample.
    pub seq: u32,
    /// Recorded publisher port identity, in little-endian byte order.
    pub writer: [u8; 16],
    /// Recorded payload fingerprint.
    pub hash: u64,
    /// Recorded body length.
    pub len: u32,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
/// One authorized turn. A worker may have at most one outstanding grant.
pub struct Grant {
    /// Original process-local take index, absent for a newly scheduled delivery.
    pub recorded_take: Option<u64>,
    /// Source timestamp reported to the recorded consumer, or virtual time for a new turn.
    pub source_ts: i64,
    /// Receive timestamp reported to the recorded consumer, or virtual time for a new turn.
    pub received_ts: i64,
    /// Writer identity visible to the subscriber receiving this frame.
    pub writer: [u8; 16],
    /// Supervisor-issued turn number.
    pub id: u64,
    /// Virtual ROS time in nanoseconds.
    pub epoch: u64,
    /// Fully qualified topic of the uniquely resolved target subscription.
    pub endpoint: String,
    /// Sequence presented to this consumer.
    pub sequence: u32,
    /// Complete Cerulion wire frame.
    pub frame: Vec<u8>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
/// Actual bytes of a successful publish in the granted callback.
pub struct Emission {
    /// Fully qualified transport topic.
    pub topic: String,
    /// Qualified message type registered by the publisher.
    pub schema_name: String,
    /// Wire schema expected on this endpoint.
    pub schema_hash: u64,
    /// Fixed wire payload length for the schema.
    pub fixed_size: u32,
    /// Complete Cerulion wire frame.
    pub frame: Vec<u8>,
}

#[derive(Debug, Serialize, Deserialize)]
/// Commands issued by the sole graph supervisor.
pub enum Command {
    /// Deliver the frame and run its callback.
    Grant(Grant),
    /// Restore the recorded state before suffix delivery.
    Restore {
        /// Original recording index of the state anchor.
        anchor_k: u64,
    },
    /// Close capture and request worker shutdown.
    Finish,
}

#[derive(Debug, Serialize, Deserialize)]
/// Observations from a single participant.
pub enum Event {
    /// Worker identity. The recording stream follows immediately.
    Hello {
        /// Operating system process ID, used only for admission.
        pid: u32,
    },
    /// Topics attached to a parked executor.
    Parked {
        /// Subscription topics owned by the parked executor.
        topics: Vec<String>,
    },
    /// The matching executor took its frame and re-entered the wait set.
    Complete {
        /// Supervisor-issued turn number.
        id: u64,
        /// Recorded publishes or actual emissions, in publication order.
        outputs: Vec<Emission>,
    },
    /// The process finished restoration at this anchor.
    Restored {
        /// Original recording index of the state anchor.
        anchor_k: u64,
    },
    /// Terminal failure; no subsequent turn may be granted.
    Failed {
        /// Failure reported by this participant.
        reason: String,
    },
    /// The worker closed its replay session.
    Finished,
}

/// Bounds both the serializer and the length advertised before allocating on receipt.
pub fn send<W: Write, T: Serialize>(writer: &mut W, value: &T) -> io::Result<()> {
    write_packet(writer, value)?;
    writer.flush()
}

fn write_packet<W: Write, T: Serialize>(writer: &mut W, value: &T) -> io::Result<()> {
    struct Packet(Vec<u8>);
    impl Write for Packet {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            if buf.len() > MAX_PACKET - self.0.len() {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "replay control packet exceeds limit",
                ));
            }
            self.0.extend_from_slice(buf);
            Ok(buf.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    let mut packet = Packet(Vec::new());
    serde_json::to_writer(&mut packet, value)?;
    writer.write_all(&(packet.0.len() as u32).to_le_bytes())?;
    writer.write_all(&packet.0)
}

/// Read exactly one bounded packet or fail on disconnect, truncation or invalid data.
pub fn recv<R: Read, T: DeserializeOwned>(reader: &mut R) -> io::Result<T> {
    let mut size = [0; 4];
    reader.read_exact(&mut size)?;
    let len = u32::from_le_bytes(size) as usize;
    if len == 0 || len > MAX_PACKET {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "invalid replay control packet length",
        ));
    }
    let mut bytes = vec![0; len];
    reader.read_exact(&mut bytes)?;
    serde_json::from_slice(&bytes).map_err(io::Error::from)
}

#[derive(Serialize, Deserialize)]
struct Inventory {
    cut: Option<RecordedCut>,
    primed: usize,
    endpoints: usize,
    takes: usize,
    outputs: usize,
}

/// Send the worker's evidence before it announces parked executors. Each
/// recorded payload travels as raw bytes, separately from its small metadata.
pub fn send_registration(writer: &mut impl Write, mut recording: Recording) -> io::Result<()> {
    send(
        writer,
        &Event::Hello {
            pid: std::process::id(),
        },
    )?;
    let primed = recording
        .cut
        .as_mut()
        .map(|cut| std::mem::take(&mut cut.prime_takes))
        .unwrap_or_default();
    let mut writer = io::BufWriter::new(writer);
    write_packet(
        &mut writer,
        &Inventory {
            cut: recording.cut,
            primed: primed.len(),
            endpoints: recording.endpoints.len(),
            takes: recording.takes.len(),
            outputs: recording.outputs.len(),
        },
    )?;
    for k in primed {
        writer.write_all(&k.to_le_bytes())?;
    }
    for endpoint in recording.endpoints {
        write_packet(&mut writer, &endpoint)?;
    }
    for mut take in recording.takes {
        let body = std::mem::take(&mut take.body);
        if body.len() > MAX_PACKET {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("recorded frame exceeds limit on {}", take.topic),
            ));
        }
        write_packet(&mut writer, &take)?;
        writer.write_all(&(body.len() as u32).to_le_bytes())?;
        writer.write_all(&body)?;
    }
    for output in recording.outputs {
        write_packet(&mut writer, &output)?;
    }
    writer.flush()
}

/// Read only this worker's registration, leaving the next executor event on
/// the stream. Collection sizes grow from records received, never from counts.
pub fn recv_registration(reader: &mut impl Read) -> io::Result<Recording> {
    let inventory: Inventory = recv(reader)?;
    let mut recording = Recording {
        cut: inventory.cut,
        ..Recording::default()
    };
    if inventory.primed != 0 {
        let cut = recording.cut.as_mut().ok_or_else(|| {
            io::Error::new(io::ErrorKind::InvalidData, "primed takes have no graph cut")
        })?;
        for _ in 0..inventory.primed {
            let mut bytes = [0; 8];
            reader.read_exact(&mut bytes)?;
            cut.prime_takes.push(u64::from_le_bytes(bytes));
        }
    }
    for _ in 0..inventory.endpoints {
        recording.endpoints.push(recv(reader)?);
    }
    for _ in 0..inventory.takes {
        let mut take: RecordedTake = recv(reader)?;
        let mut bytes = [0; 4];
        reader.read_exact(&mut bytes)?;
        let n = u32::from_le_bytes(bytes) as usize;
        if n > MAX_PACKET || !take.body.is_empty() {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "invalid recorded frame length or inline payload",
            ));
        }
        take.body.resize(n, 0);
        reader.read_exact(&mut take.body)?;
        recording.takes.push(take);
    }
    for _ in 0..inventory.outputs {
        recording.outputs.push(recv(reader)?);
    }
    Ok(recording)
}

/// Connect to the control socket staged for this process.
pub fn connect() -> io::Result<UnixStream> {
    let path = std::env::var_os(SOCKET_ENV)
        .ok_or_else(|| io::Error::other("missing graph control socket"))?;
    let cookie = std::env::var(COOKIE_ENV)
        .map_err(|_| io::Error::other("missing graph admission cookie"))?;
    if cookie.len() != 64 || !cookie.bytes().all(|b| b.is_ascii_hexdigit()) {
        return Err(io::Error::other("invalid graph admission cookie"));
    }
    let mut socket = UnixStream::connect(path)?;
    socket.write_all(cookie.as_bytes())?;
    Ok(socket)
}

fn validate_lease(file: &File, path: &Path) -> io::Result<()> {
    let other = OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK)
        .open(path)?;
    let named = other.metadata()?;
    let inherited = file.metadata()?;
    if !named.is_file()
        || named.uid() != current_euid()
        || named.dev() != inherited.dev()
        || named.ino() != inherited.ino()
    {
        return Err(io::Error::other(
            "stdin does not hold the graph namespace lease",
        ));
    }
    match other.try_lock() {
        Err(std::fs::TryLockError::WouldBlock) => (),
        Err(std::fs::TryLockError::Error(e)) => return Err(e),
        Ok(()) => {
            other.unlock()?;
            return Err(io::Error::other("graph namespace lease was not locked"));
        }
    }
    file.try_lock().map_err(|_| {
        io::Error::other("the inherited descriptor does not own the graph namespace lease")
    })
}

/// Join the launcher's exclusive open file description before opening any port.
pub fn join_transport(config: TransportConfig) -> Result<(Arc<TransportManager>, u32), String> {
    static LEASE: OnceLock<File> = OnceLock::new();
    let slot = std::env::var(SLOT_ENV)
        .ok()
        .and_then(|s| s.parse::<u32>().ok())
        .filter(|&s| s < RESIM_NAMESPACE_SLOTS)
        .ok_or_else(|| "invalid graph replay slot".to_string())?;
    let base = Config::global_config();
    let path = resim_slot_lock_dir(base).join(format!("cer_resim_{slot:08x}.lock"));
    let file = File::from(
        io::stdin()
            .as_fd()
            .try_clone_to_owned()
            .map_err(|e| e.to_string())?,
    );
    validate_lease(&file, &path).map_err(|e| format!("invalid graph replay lease: {e}"))?;
    let ix = resim_ix_config(base, slot)?;
    let transport = TransportManager::init_with_config(config, ix)
        .or_else(|_| TransportManager::get())
        .map_err(|e| e.to_string())?;
    verify_resim_transport_prefix(
        &transport.iox_config().global.prefix.to_string(),
        &resim_namespace_prefix(slot),
    )?;
    let _ = LEASE.set(file);
    Ok((transport, slot))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::resim_slots::{claim_resim_slot, try_lock_existing_slot, ExistingLockAttempt};

    fn recorded_image(seq: u32, body: Vec<u8>) -> RecordedTake {
        RecordedTake {
            source_ts: 37,
            received_ts: 39,
            writer_token: None,
            k: u64::from(seq) + 1,
            topic: "/image".into(),
            seq,
            body,
            epoch: 41,
            writer: [11; 16],
        }
    }

    #[test]
    fn registration_streams_more_than_one_control_packets_worth_of_recorded_images() {
        let (mut writer, reader) = UnixStream::pair().unwrap();
        let producer = std::thread::spawn(move || {
            // Each of these bytes would take four characters in a JSON array.
            let takes = (0..17)
                .map(|seq| recorded_image(seq, vec![200 + seq as u8; 1024 * 1024]))
                .collect();
            send_registration(
                &mut writer,
                Recording {
                    cut: Some(RecordedCut {
                        anchor_k: None,
                        pre_k: 4,
                        open_k: 9,
                        prime_takes: vec![1, 3],
                        verify_from_k: Some(6),
                    }),
                    takes,
                    ..Recording::default()
                },
            )
            .unwrap();
            send(
                &mut writer,
                &Event::Parked {
                    topics: vec!["/image".into()],
                },
            )
            .unwrap();
        });
        let mut reader = io::BufReader::new(reader);
        assert!(matches!(
            recv::<_, Event>(&mut reader).unwrap(),
            Event::Hello { .. }
        ));
        let received = recv_registration(&mut reader).unwrap();
        assert_eq!(received.cut.unwrap().prime_takes, [1, 3]);
        assert_eq!(received.takes.len(), 17);
        for (i, take) in received.takes.iter().enumerate() {
            assert_eq!((take.seq, take.k), (i as u32, i as u64 + 1));
            assert_eq!(take.writer, [11; 16]);
            assert_eq!(take.body.len(), 1024 * 1024);
            assert!(take.body.iter().all(|b| *b == 200 + i as u8));
        }
        assert!(
            matches!(recv::<_, Event>(&mut reader).unwrap(), Event::Parked { topics } if topics == ["/image"])
        );
        producer.join().unwrap();
    }

    #[test]
    fn admission_rejects_a_truncated_or_oversized_recorded_body() {
        let mut packet = Vec::new();
        send_registration(
            &mut packet,
            Recording {
                takes: vec![recorded_image(3, vec![9, 8, 7])],
                ..Recording::default()
            },
        )
        .unwrap();
        let tail = packet.len();
        let mut short = &packet[..tail - 1];
        let _: Event = recv(&mut short).unwrap();
        assert_eq!(
            recv_registration(&mut short).unwrap_err().kind(),
            io::ErrorKind::UnexpectedEof
        );
        packet[tail - 7..tail - 3].copy_from_slice(&u32::MAX.to_le_bytes());
        let mut oversized = packet.as_slice();
        let _: Event = recv(&mut oversized).unwrap();
        assert_eq!(
            recv_registration(&mut oversized).unwrap_err().kind(),
            io::ErrorKind::InvalidData
        );
    }

    #[test]
    fn only_an_inherited_locked_description_admits_a_worker_and_the_last_close_releases_it() {
        let dir = tempfile::tempdir().unwrap();
        let parent = claim_resim_slot(dir.path(), 1, |_| Ok(()))
            .unwrap()
            .share_with_workers();
        let path = dir.path().join("cer_resim_00000000.lock");
        let worker = parent.lock_file().try_clone().unwrap();
        let by_name = File::open(&path).unwrap();
        assert!(validate_lease(&by_name, &path).is_err());
        validate_lease(&worker, &path).unwrap();
        drop(parent);
        assert!(claim_resim_slot(dir.path(), 1, |_| Ok(())).is_err());
        drop(worker);
        assert!(validate_lease(&by_name, &path).is_err());
        // A concurrent fork may briefly retain a close-on-exec descriptor.
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(3);
        loop {
            if matches!(
                try_lock_existing_slot(&path, current_euid()).unwrap(),
                ExistingLockAttempt::Acquired(_)
            ) {
                break;
            }
            assert!(
                std::time::Instant::now() < deadline,
                "worker lease survived its last close"
            );
            std::thread::yield_now();
        }
    }

    const LEASE_ROLE: &str = "CERULION_TEST_GRAPH_LEASE_ROLE";
    const LEASE_DIR: &str = "CERULION_TEST_GRAPH_LEASE_DIR";

    fn lease_process(role: &str, dir: &Path) -> std::process::Command {
        let mut cmd = std::process::Command::new(std::env::current_exe().unwrap());
        cmd.args([
            "--exact",
            "graph_replay::tests::lease_process_helper",
            "--ignored",
        ])
        .env(LEASE_ROLE, role)
        .env(LEASE_DIR, dir)
        .stdout(std::process::Stdio::null());
        cmd
    }

    #[test]
    #[ignore = "spawned by the owner-death test"]
    fn lease_process_helper() {
        let dir = std::path::PathBuf::from(std::env::var_os(LEASE_DIR).unwrap());
        match std::env::var(LEASE_ROLE).unwrap().as_str() {
            "owner" => {
                let owner = claim_resim_slot(&dir, 1, |_| Ok(()))
                    .unwrap()
                    .share_with_workers();
                let status = lease_process("worker", &dir)
                    .stdin(owner.lock_file().try_clone().unwrap())
                    .status()
                    .unwrap();
                assert!(status.success());
            }
            "worker" => {
                let inherited = File::from(std::io::stdin().as_fd().try_clone_to_owned().unwrap());
                validate_lease(&inherited, &dir.join("cer_resim_00000000.lock")).unwrap();
                std::fs::write(dir.join("ready"), b"").unwrap();
                let end = std::time::Instant::now() + std::time::Duration::from_secs(10);
                while !dir.join("stop").exists() && dir.exists() && std::time::Instant::now() < end
                {
                    std::thread::sleep(std::time::Duration::from_millis(10));
                }
            }
            _ => panic!("unknown lease test role"),
        }
    }

    #[test]
    fn a_killed_supervisor_cannot_release_a_running_workers_slot() {
        let dir = tempfile::tempdir().unwrap();
        let mut owner = lease_process("owner", dir.path()).spawn().unwrap();
        let end = std::time::Instant::now() + std::time::Duration::from_secs(8);
        while !dir.path().join("ready").exists() {
            assert!(owner.try_wait().unwrap().is_none() && std::time::Instant::now() < end);
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        owner.kill().unwrap();
        owner.wait().unwrap();
        assert!(claim_resim_slot(dir.path(), 1, |_| Ok(())).is_err());
        std::fs::write(dir.path().join("stop"), b"").unwrap();
        let end = std::time::Instant::now() + std::time::Duration::from_secs(4);
        while claim_resim_slot(dir.path(), 1, |_| Ok(())).is_err() {
            assert!(
                std::time::Instant::now() < end,
                "no slot after the last worker exited"
            );
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
    }

    #[test]
    fn partial_or_oversized_control_messages_cannot_be_accepted() {
        for data in [Vec::from(u32::MAX.to_le_bytes()), vec![3, 0, 0, 0, b'{']] {
            assert!(recv::<_, Event>(&mut data.as_slice()).is_err());
        }
    }
}
