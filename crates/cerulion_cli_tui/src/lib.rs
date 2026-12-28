// SPDX-License-Identifier: AGPL-3.0-only
//! Cerulion TUI — interactive terminal dashboard for monitoring nodes, topics,
//! and message flow in real-time.
//!
//! Built on ratatui + crossterm with a clean separation between state (`app`),
//! rendering (`ui`), and input handling (`event`).

// P12 (the AGENTS.md logging convention): library code never prints — it logs through
// `tracing`. Scoped `not(test)` so unit tests keep printing diagnostics, and
// applied at the crate root rather than in `[workspace.lints]` because that
// table cannot distinguish a lib target from a test binary. Pinned by
// `crates/cerulion_cli_engine/tests/library_print_ban_test.rs`.
#![cfg_attr(not(test), deny(clippy::print_stdout, clippy::print_stderr))]

pub mod app;
pub mod event;
pub mod terminal;
pub mod ui;

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex, OnceLock};
use std::time::{Duration, Instant};

use app::{App, EchoEntry};
use event::EventResult;

const MAX_ECHO_BATCH_PER_TURN: usize = 64;
const WATCHDOG_POLL_INTERVAL: Duration = Duration::from_millis(25);
const WATCHDOG_GRACE_PERIOD: Duration = Duration::from_millis(500);
const WATCHDOG_RESTORE_TIMEOUT: Duration = Duration::from_millis(100);

static STOP_REQUESTED: AtomicBool = AtomicBool::new(false);
static SIGNAL_HANDLER: OnceLock<Result<(), String>> = OnceLock::new();

fn install_signal_handler() -> std::io::Result<()> {
    STOP_REQUESTED.store(false, Ordering::SeqCst);
    let res = SIGNAL_HANDLER.get_or_init(|| {
        ctrlc::set_handler(|| {
            STOP_REQUESTED.store(true, Ordering::SeqCst);
        })
        .map_err(|e| e.to_string())
    });
    match res {
        Ok(()) => Ok(()),
        Err(msg) => Err(std::io::Error::other(msg.clone())),
    }
}

struct WatchdogState {
    exited: bool,
    shutting_down: bool,
}

struct ShutdownWatchdog {
    state: Arc<(Mutex<WatchdogState>, Condvar)>,
    watchdog_handle: Option<std::thread::JoinHandle<()>>,
    restore_handle: Option<std::thread::JoinHandle<()>>,
}

impl ShutdownWatchdog {
    fn spawn() -> std::io::Result<Self> {
        let state = Arc::new((
            Mutex::new(WatchdogState {
                exited: false,
                shutting_down: false,
            }),
            Condvar::new(),
        ));
        let (restore_req_tx, restore_req_rx) = std::sync::mpsc::sync_channel::<()>(1);
        let (restore_done_tx, restore_done_rx) = std::sync::mpsc::sync_channel::<()>(1);

        let restore_handle = std::thread::Builder::new()
            .name("tui-watchdog-restore".to_string())
            .spawn(move || {
                if restore_req_rx.recv().is_ok() {
                    let _ = crossterm::execute!(
                        std::io::stdout(),
                        crossterm::terminal::LeaveAlternateScreen,
                        crossterm::event::DisableMouseCapture,
                        crossterm::cursor::Show
                    );
                    let _ = restore_done_tx.send(());
                }
            })?;

        let worker_state = Arc::clone(&state);
        let watchdog_handle = match std::thread::Builder::new()
            .name("tui-shutdown-watchdog".to_string())
            .spawn(move || watchdog_loop(&worker_state, restore_req_tx, restore_done_rx))
        {
            Ok(handle) => handle,
            Err(err) => {
                // `restore_req_tx` was moved into the failed closure and dropped,
                // so the restore worker exits its `recv()` immediately.
                let _ = restore_handle.join();
                return Err(err);
            }
        };

        Ok(Self {
            state,
            watchdog_handle: Some(watchdog_handle),
            restore_handle: Some(restore_handle),
        })
    }

    // Serialize raw-mode activation with the watchdog's disable-and-exit path.
    // The lock is held only across the raw-mode ioctl, never across stdout writes.
    fn enable_raw_mode_or_wait_for_exit(&self) -> std::io::Result<()> {
        let (lock, cvar) = &*self.state;
        let mut state = lock.lock().unwrap_or_else(|e| e.into_inner());
        if state.shutting_down {
            // Watchdog already began disabling raw mode and exiting. Wait here
            // instead of returning (dropping the watchdog would cancel exit).
            while !state.exited {
                state = cvar.wait(state).unwrap_or_else(|e| e.into_inner());
            }
            return Ok(());
        }
        crossterm::terminal::enable_raw_mode()
    }
}

impl Drop for ShutdownWatchdog {
    fn drop(&mut self) {
        let (lock, cvar) = &*self.state;
        let mut state = lock.lock().unwrap_or_else(|e| e.into_inner());
        state.exited = true;
        cvar.notify_all();
        drop(state);
        if let Some(handle) = self.watchdog_handle.take() {
            let _ = handle.join();
        }
        // Joining the watchdog drops `restore_req_tx`, unblocking the restore
        // worker without triggering any stdout writes on normal teardown.
        if let Some(handle) = self.restore_handle.take() {
            let _ = handle.join();
        }
    }
}

// Watchdog fallback when a signal arrives while shutdown is delayed (for
// example during a slow refresh or while stdout is blocked on a stalled reader
// under SA_RESTART). After giving the main thread a grace period to finish
// normal teardown, record shutdown under the state lock, restore raw mode via
// ioctl (which never writes to stdout), signal the pre-spawned restore worker
// to write the remaining screen restore sequences with a bounded wait so a
// stalled stdout cannot hang shutdown, and exit cleanly with status 0.
#[allow(clippy::disallowed_methods)]
fn watchdog_loop(
    state: &(Mutex<WatchdogState>, Condvar),
    restore_req_tx: std::sync::mpsc::SyncSender<()>,
    restore_done_rx: std::sync::mpsc::Receiver<()>,
) {
    let (lock, cvar) = state;
    let mut guard = lock.lock().unwrap_or_else(|e| e.into_inner());

    while !guard.exited {
        if STOP_REQUESTED.load(Ordering::Relaxed) {
            let deadline = Instant::now() + WATCHDOG_GRACE_PERIOD;
            while !guard.exited {
                let remaining = deadline.saturating_duration_since(Instant::now());
                if remaining.is_zero() {
                    guard.shutting_down = true;
                    let _ = crossterm::terminal::disable_raw_mode();
                    drop(guard);
                    let _ = restore_req_tx.send(());
                    let _ = restore_done_rx.recv_timeout(WATCHDOG_RESTORE_TIMEOUT);
                    std::process::exit(0);
                }
                let (next, _) = cvar
                    .wait_timeout(guard, remaining)
                    .unwrap_or_else(|e| e.into_inner());
                guard = next;
            }
            return;
        }
        let (next, _) = cvar
            .wait_timeout(guard, WATCHDOG_POLL_INTERVAL)
            .unwrap_or_else(|e| e.into_inner());
        guard = next;
    }
}

/// Run the TUI dashboard main loop.
///
/// Discovers the workspace (if any) to populate node/topic data, then enters
/// the render-poll-update loop until the user presses `q` or Ctrl+C, or the
/// process receives SIGINT/SIGTERM.
///
/// Terminal is always restored on exit, including on external SIGINT/SIGTERM
/// and if the main loop panics.
pub fn run() -> std::io::Result<()> {
    install_signal_handler()?;
    if STOP_REQUESTED.load(Ordering::Relaxed) {
        return Ok(());
    }

    let watchdog = ShutdownWatchdog::spawn()?;
    watchdog.enable_raw_mode_or_wait_for_exit()?;
    let mut terminal = terminal::init_after_raw_mode()?;
    let mut app = App::new();

    // Load initial data (best-effort; errors just leave lists empty)
    refresh_data(&mut app);

    // Install a panic hook that restores the terminal before printing the panic.
    let original_hook = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        let _ = crossterm::terminal::disable_raw_mode();
        let _ = crossterm::execute!(
            std::io::stdout(),
            crossterm::terminal::LeaveAlternateScreen,
            crossterm::event::DisableMouseCapture,
            crossterm::cursor::Show
        );
        original_hook(info);
    }));

    let result = main_loop(&mut terminal, &mut app);

    // Restore panic hook before restoring terminal (avoid double-restore on future panics)
    let _ = std::panic::take_hook();

    let restore_result = terminal::restore(&mut terminal);
    drop(watchdog);
    restore_result?;
    result
}

fn main_loop(terminal: &mut terminal::Tui, app: &mut App) -> std::io::Result<()> {
    let mut last_refresh = std::time::Instant::now();

    // Echo subscriber: lazily created (and re-created) when the user
    // selects a topic via Enter on the Topics tab. Held across iterations
    // so we drain new samples on every loop turn rather than missing
    // messages between renders.
    let mut echo_state: Option<EchoSubscription> = None;

    while app.running && !STOP_REQUESTED.load(Ordering::Relaxed) {
        match terminal.draw(|f| ui::draw(f, app)) {
            Ok(_) => {}
            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
            Err(e) => return Err(e),
        }

        // Poll for keyboard events (50ms; responsive to keypresses and signals)
        match event::poll_event(Duration::from_millis(50)) {
            Ok(Some(key)) => {
                if let EventResult::Quit = event::handle_key(app, key) {
                    app.running = false;
                }
            }
            Ok(None) => {}
            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
            Err(e) => return Err(e),
        }

        if STOP_REQUESTED.load(Ordering::Relaxed) {
            break;
        }

        // Refresh data every 2 seconds
        if last_refresh.elapsed() >= Duration::from_secs(2) {
            refresh_data(app);
            last_refresh = std::time::Instant::now();
        }

        // Drive the Echo tab: keep a live iceoryx2 subscriber on whichever
        // topic the user selected, and drain any new samples into the app
        // ring buffer before the next render. Mirrors `topic_cmd::topic_echo`
        // — same schema-aware decoding for the well-known message types.
        pump_echo(&mut echo_state, app);
    }

    Ok(())
}

/// Active subscription for the Echo tab.
struct EchoSubscription {
    topic: String,
    subscriber: cerulion_core::transport::subscriber::CerulionSubscriber,
}

/// Drain any new echo messages into `app.echo_messages`, creating /
/// re-creating the subscriber when the selected topic changes.
fn pump_echo(state: &mut Option<EchoSubscription>, app: &mut App) {
    let target = app.echo_topic.clone();

    match (&state, &target) {
        (Some(active), Some(want)) if &active.topic == want => {}
        _ => {
            *state = target
                .as_deref()
                .and_then(|topic| new_subscription(topic).ok());
        }
    }

    let Some(sub) = state.as_ref() else { return };

    for _ in 0..MAX_ECHO_BATCH_PER_TURN {
        if STOP_REQUESTED.load(Ordering::Relaxed) {
            break;
        }
        let received = sub.subscriber.try_receive_one(
            |msg: cerulion_core::transport::subscriber::ReceivedMessage<'_>| {
                let header = msg.header();
                let payload = msg.payload();
                // Layout-sensitive wire hash (layout + FQN): single source of truth for the
                // pinned schema hashes - a `const fn` over the name alone cannot
                // reproduce a layout-sensitive hash. Kept in sync with the
                // generated constants by `pinned_hashes_match_generated_constants`
                // in cerulion_cli_engine/tests/integration_test.rs.
                const STD_MSGS_STRING: u64 =
                    cerulion_cli_engine::topic_cmd::STD_MSGS_STRING_SCHEMA_HASH;
                const SENSOR_MSGS_IMAGE: u64 =
                    cerulion_cli_engine::topic_cmd::SENSOR_MSGS_IMAGE_SCHEMA_HASH;

                let preview = match header.schema_hash {
                    STD_MSGS_STRING => decode_string(payload)
                        .map(|s| format!("{:?}", s))
                        .unwrap_or_else(|| "<undecodable string>".to_string()),
                    SENSOR_MSGS_IMAGE => decode_image_meta(payload)
                        .map(|(w, h)| format!("Image {}×{} ({} bytes)", w, h, payload.len()))
                        .unwrap_or_else(|| "<undecodable image>".to_string()),
                    _ => payload
                        .iter()
                        .take(32)
                        .map(|b| format!("{:02x}", b))
                        .collect::<Vec<_>>()
                        .join(" "),
                };

                app.push_echo(EchoEntry {
                    sequence: header.sequence,
                    timestamp_ns: header.timestamp_ns,
                    schema_hash: header.schema_hash,
                    size: header.total_size,
                    payload_hex: preview,
                });
            },
        );
        match received {
            Ok(true) => {}
            Ok(false) | Err(_) => break,
        }
    }
}

fn new_subscription(topic: &str) -> Result<EchoSubscription, cerulion_core::TransportError> {
    let transport = cerulion_core::TransportManager::get_or_init()?;
    let subscriber = transport.create_subscriber(topic)?;
    Ok(EchoSubscription {
        topic: topic.to_string(),
        subscriber,
    })
}

fn decode_string(payload: &[u8]) -> Option<String> {
    if payload.len() < 8 {
        return None;
    }
    let off = u32::from_le_bytes(payload[0..4].try_into().ok()?) as usize;
    let len = u32::from_le_bytes(payload[4..8].try_into().ok()?) as usize;
    let end = off.checked_add(len)?;
    if end > payload.len() {
        return None;
    }
    std::str::from_utf8(&payload[off..end])
        .ok()
        .map(str::to_string)
}

fn decode_image_meta(payload: &[u8]) -> Option<(u32, u32)> {
    if payload.len() < 16 + 24 {
        return None;
    }
    let height = u32::from_le_bytes(payload[0..4].try_into().ok()?);
    let width = u32::from_le_bytes(payload[4..8].try_into().ok()?);
    Some((width, height))
}

/// Refresh node and topic lists from the workspace / iceoryx2 services.
///
/// The TUI does not require a workspace — topics come from live iceoryx2
/// service discovery and work from any directory. Workspace discovery is
/// best-effort: when it succeeds, the Nodes pane is populated; when it
/// fails, the pane renders a hint pointing the user at the right command.
fn refresh_data(app: &mut App) {
    match cerulion_cli_engine::workspace::CerulionWorkspace::discover(
        &std::env::current_dir().unwrap_or_default(),
    ) {
        Ok(ws) => {
            app.nodes = cerulion_cli_engine::node_cmd::node_list(&ws.nodes_dir).unwrap_or_default();
            app.workspace_root = Some(ws.root);
        }
        Err(_) => {
            app.nodes.clear();
            app.workspace_root = None;
        }
    }

    // Topics come from iceoryx2 service discovery, independent of the workspace.
    app.topics = cerulion_cli_engine::topic_cmd::topic_list()
        .map(|topics| topics.into_iter().map(|t| t.name).collect())
        .unwrap_or_default();
}
