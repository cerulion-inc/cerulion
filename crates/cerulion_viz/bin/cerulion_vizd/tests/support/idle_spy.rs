// SPDX-License-Identifier: AGPL-3.0-only
//! Idle holding sockets stay open until EOF or fixture shutdown.

use std::io::{BufRead, BufReader, ErrorKind, Write};
use std::os::unix::net::UnixStream;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

/// Peer-closed UDS error kinds on read/write/setup across Linux and macOS.
/// On macOS, reading/writing a peer-closed UDS can yield `NotConnected`
/// (`ENOTCONN`) where Linux yields `BrokenPipe` or `ConnectionReset`.
pub fn is_peer_closed(error: &std::io::Error) -> bool {
    matches!(
        error.kind(),
        ErrorKind::UnexpectedEof
            | ErrorKind::BrokenPipe
            | ErrorKind::ConnectionReset
            | ErrorKind::NotConnected
    )
}

/// Configure an accepted spy stream and send the netd Hello banner.
/// Returns `None` if the client closed its end before setup completed (for
/// example when a bounded status probe times out before the worker runs).
#[allow(dead_code)]
pub fn accept_and_greet(
    stream: &mut UnixStream,
    read_timeout: Duration,
) -> Option<BufReader<UnixStream>> {
    assert!(!read_timeout.is_zero(), "spy read_timeout must be non-zero");
    if let Err(error) = stream.set_nonblocking(false) {
        if is_peer_closed(&error) {
            return None;
        }
        panic!("spy set_nonblocking failed: {error}");
    }
    if let Err(error) = stream.set_read_timeout(Some(read_timeout)) {
        // On macOS XNU, `setsockopt(SO_RCVTIMEO)` on a peer-closed UDS returns
        // OS `EINVAL` (`InvalidInput` with `raw_os_error().is_some()`).
        if is_peer_closed(&error)
            || (error.kind() == ErrorKind::InvalidInput && error.raw_os_error().is_some())
        {
            return None;
        }
        panic!("spy set_read_timeout failed: {error}");
    }
    if let Err(error) = writeln!(stream, "{}", cerulion_netd::Hello::new().to_json_line()) {
        if is_peer_closed(&error) {
            return None;
        }
        panic!("spy hello write failed: {error}");
    }
    let cloned = match stream.try_clone() {
        Ok(cloned) => cloned,
        Err(error) if is_peer_closed(&error) => return None,
        Err(error) => panic!("spy stream clone failed: {error}"),
    };
    Some(BufReader::new(cloned))
}

#[allow(dead_code)]
pub fn read_request(reader: &mut impl BufRead, running: &AtomicBool) -> Option<String> {
    let mut line = String::new();
    loop {
        match reader.read_line(&mut line) {
            Ok(0) => {
                assert!(
                    line.is_empty(),
                    "spy client closed a partial request: {line:?}"
                );
                return None;
            }
            Ok(_) => return Some(line),
            Err(error) if matches!(error.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => {
                if !running.load(Ordering::Acquire) {
                    return None;
                }
                // An idle source holds its mirror without sending heartbeats.
                // Retain partial framing and wait for its next request or EOF.
            }
            Err(error) if is_peer_closed(&error) => {
                assert!(
                    line.is_empty(),
                    "spy client closed a partial request: {line:?}"
                );
                return None;
            }
            Err(error) => panic!("spy request read failed: {error}"),
        }
    }
}
