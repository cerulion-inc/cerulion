// SPDX-License-Identifier: AGPL-3.0-only
//! One automatic registration attempt and one owned robot-server child.
//!
//! Gateway startup never waits for account HTTP or this supervisor. Failure
//! leaves the local gateway available; shutdown gracefully stops and reaps the
//! remote server currently owned by the worker.

use std::io::{self, Read};
use std::path::{Component, Path, PathBuf};
use std::process::{Child, Command, ExitStatus, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use serde::Deserialize;

const BOOTSTRAP_TIMEOUT: Duration = Duration::from_secs(120);
const POLL_INTERVAL: Duration = Duration::from_millis(50);
const OUTBOUND_READY_POLL_INTERVAL: Duration = Duration::from_millis(20);
const OUTBOUND_READY_TIMEOUT: Duration = Duration::from_secs(5);
const FACT_REFRESH_WINDOW: Duration = Duration::from_secs(10);
const FACT_REFRESH_INTERVAL: Duration = Duration::from_millis(250);
const MAX_RESULT_BYTES: u64 = 16 * 1024;
/// Attempts of the registration/writer/server sequence before the supervisor
/// stops retrying for the life of this daemon.
const MAX_ATTEMPTS: u32 = 30;
const FIRST_RETRY_DELAY: Duration = Duration::from_secs(5);
/// A sequence that stayed up this long counts as healthy: its failure starts
/// the attempt count again from 1.
const HEALTHY_RUN: Duration = Duration::from_secs(600);

/// The attempt number of a failure: `attempt` (1-based) unless the failed
/// sequence ran for at least [`HEALTHY_RUN`], which makes it attempt 1.
fn counted_attempt(attempt: u32, ran_for: Duration) -> u32 {
    if ran_for >= HEALTHY_RUN {
        1
    } else {
        attempt
    }
}
const MAX_RETRY_DELAY: Duration = Duration::from_secs(300);

/// The wait before attempt `attempt + 1` after attempt `attempt` (1-based)
/// failed: 5 s doubling to a 300 s cap; `None` once [`MAX_ATTEMPTS`] are spent.
fn retry_delay(attempt: u32) -> Option<Duration> {
    if attempt >= MAX_ATTEMPTS {
        return None;
    }
    let doublings = attempt.saturating_sub(1).min(16);
    Some(
        FIRST_RETRY_DELAY
            .saturating_mul(1u32 << doublings)
            .min(MAX_RETRY_DELAY),
    )
}

/// Sleep for `delay` in [`POLL_INTERVAL`] steps; `false` when `running` cleared.
fn wait_while_running(running: &AtomicBool, delay: Duration) -> bool {
    let until = Instant::now() + delay;
    while running.load(Ordering::SeqCst) {
        let now = Instant::now();
        if now >= until {
            return true;
        }
        std::thread::sleep(POLL_INTERVAL.min(until - now));
    }
    false
}

/// Background owner of the registration/writer/server process sequence.
pub struct RobotSupervisor {
    running: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
    stop_grace: Duration,
}

impl RobotSupervisor {
    /// Start after netd acquires its singleton and a run registers egress (or
    /// explicit LISTEN requests standing serving). Endpoint transfer happens on
    /// this worker after provisioning, immediately before the real child starts.
    pub fn start(
        running: Arc<AtomicBool>,
        gateway: Arc<crate::GatewayEgressPlane>,
        mirror: Arc<dyn crate::mirror::MirrorPlane>,
        holds_endpoint: Arc<AtomicBool>,
    ) -> io::Result<Self> {
        let worker_running = Arc::clone(&running);
        let stop_grace = epoch_sync_stop_grace_from_env();
        let thread = std::thread::Builder::new()
            .name("netd-robot-supervisor".into())
            .spawn(move || {
                let ownership = EndpointOwnership {
                    mirror,
                    held: holds_endpoint,
                    stop_grace,
                };
                let mut attempt = 0u32;
                while worker_running.load(Ordering::SeqCst) {
                    attempt += 1;
                    let started = Instant::now();
                    let result = run(&worker_running, &ownership, |eid| {
                        // This callback runs after the child passes try_wait.
                        // Serving recovered even if refreshing the beacon fails.
                        gateway.set_robot_startup_error(None);
                        let refreshed = gateway
                            .refresh_robot_beacon(eid)
                            .map_err(|error| error.to_string())?;
                        Ok(refreshed)
                    });
                    let Err(error) = result else { return };
                    attempt = counted_attempt(attempt, started.elapsed());
                    if !worker_running.load(Ordering::SeqCst) {
                        return;
                    }
                    gateway.set_robot_startup_error(Some(error.clone()));
                    match retry_delay(attempt) {
                        Some(delay) => {
                            tracing::warn!(
                                error = %error,
                                attempt,
                                retry_in_s = delay.as_secs(),
                                "robot remote startup failed; local gateway remains available"
                            );
                            if !wait_while_running(&worker_running, delay) {
                                return;
                            }
                        }
                        None => {
                            tracing::error!(
                                error = %error,
                                attempts = attempt,
                                "robot remote startup failed and will not be retried until \
                                 cerulion-netd restarts; local gateway remains available"
                            );
                            return;
                        }
                    }
                }
            })?;
        Ok(Self {
            running,
            thread: Some(thread),
            stop_grace,
        })
    }

    /// The shutdown budget for a running revocation fetch
    /// ([`EPOCH_SYNC_STOP_GRACE_ENV`]), excluding [`remoted_stop_grace`].
    pub fn stop_grace(&self) -> Duration {
        self.stop_grace
    }

    /// Stop and reap the owned child before netd tears down its LAN plane.
    pub fn shutdown(&mut self) {
        self.running.store(false, Ordering::SeqCst);
        if let Some(thread) = self.thread.take() {
            if thread.join().is_err() {
                tracing::error!("robot supervisor thread panicked during shutdown");
            }
        }
    }
}

impl Drop for RobotSupervisor {
    fn drop(&mut self) {
        self.shutdown();
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Prepared {
    version: u16,
    registration_bundle: PathBuf,
    robot_id: String,
    endpoint_id: String,
    owner_account: String,
}

#[derive(Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
struct Provisioned {
    version: u16,
    robot_id: String,
    endpoint_id: String,
    owner_account: String,
}

fn absolute_without_traversal(path: &Path) -> bool {
    path.is_absolute()
        && !path
            .components()
            .any(|part| matches!(part, Component::ParentDir | Component::CurDir))
}

fn is_identity(value: &str) -> bool {
    value.len() == 64
        && value
            .bytes()
            .all(|byte| byte.is_ascii_digit() || (b'a'..=b'f').contains(&byte))
}

fn validate_prepared(prepared: &Prepared, root: &Path) -> Result<(), String> {
    if prepared.version != 1
        || !is_identity(&prepared.robot_id)
        || !is_identity(&prepared.endpoint_id)
        || !is_identity(&prepared.owner_account)
        || !absolute_without_traversal(&prepared.registration_bundle)
        || !prepared.registration_bundle.starts_with(root)
    {
        return Err("registration worker returned an invalid identity or bundle path".into());
    }
    Ok(())
}

fn run(
    running: &AtomicBool,
    ownership: &EndpointOwnership,
    refresh_facts: impl Fn(&str) -> Result<bool, String>,
) -> Result<(), String> {
    let root = cerulion_discovery::robot_state::resolve()
        .ok_or_else(|| "no home directory is available for robot state".to_string())?;
    if !absolute_without_traversal(&root) {
        return Err("robot state root must be absolute and contain no traversal".into());
    }
    let current = std::env::current_exe().map_err(|error| error.to_string())?;
    let canonical = std::fs::canonicalize(&current).ok();
    let remoted = resolve_sibling(
        "cerulion-remoted",
        &current,
        canonical.as_deref(),
        is_executable,
    )?;
    // A robot paired without account enrollment has no registration bundle.
    // Its authenticated persistent trust is enough; never invent a login step.
    let paired = crate::serving_login::saved_robot(&root).ok();
    let paired = paired.map(|saved| Provisioned {
        version: 1,
        robot_id: saved.robot_id,
        endpoint_id: saved.endpoint_id,
        owner_account: saved.owner_account,
    });
    if let Some(provisioned) = paired {
        let cli = if root
            .join("robot-registration.json")
            .try_exists()
            .map_err(|error| error.to_string())?
        {
            match resolve_sibling("cerulion", &current, canonical.as_deref(), is_executable) {
                Ok(cli) => Some(cli),
                Err(error) => {
                    tracing::warn!(error = %error, "claimed robot serves cached trust but its revocation fetch worker is unavailable");
                    None
                }
            }
        } else {
            None
        };
        return serve(
            &root,
            &remoted,
            cli,
            provisioned,
            running,
            ownership,
            refresh_facts,
        );
    }
    let cli = resolve_sibling("cerulion", &current, canonical.as_deref(), is_executable)?;
    let deadline = Instant::now() + BOOTSTRAP_TIMEOUT;
    let mut registration = Command::new(&cli);
    registration
        .arg("bootstrap-robot")
        .arg("--state-root")
        .arg(&root);
    let prepared: Prepared = run_json(registration, "account registration", deadline, running)?;
    validate_prepared(&prepared, &root)?;
    let mut writer = Command::new(&remoted);
    writer
        .arg("--state-root")
        .arg(&root)
        .arg("--provision-bundle")
        .arg(&prepared.registration_bundle);
    let provisioned: Provisioned = run_json(writer, "robot state writer", deadline, running)?;
    if provisioned
        != (Provisioned {
            version: 1,
            robot_id: prepared.robot_id,
            endpoint_id: prepared.endpoint_id,
            owner_account: prepared.owner_account,
        })
    {
        return Err("robot state writer returned a different registered identity".into());
    }
    serve(
        &root,
        &remoted,
        Some(cli),
        provisioned,
        running,
        ownership,
        refresh_facts,
    )
}

struct EndpointOwnership {
    mirror: Arc<dyn crate::mirror::MirrorPlane>,
    held: Arc<AtomicBool>,
    stop_grace: Duration,
}

struct OwnedEndpoint<'a>(&'a EndpointOwnership);

impl EndpointOwnership {
    fn begin(&self, root: &Path) -> Result<OwnedEndpoint<'_>, String> {
        let _fence =
            crate::serving_hold::IdleFence::try_acquire(&crate::serving_hold::fence_path(root))
                .map_err(|error| error.to_string())?
                .ok_or_else(|| "remote serving endpoint still has active work".to_owned())?;
        self.held.store(true, Ordering::Release);
        let lease = OwnedEndpoint(self);
        // The guard restores ownership even if transfer or child spawn fails.
        self.mirror.begin_serving()?;
        Ok(lease)
    }
}

impl Drop for OwnedEndpoint<'_> {
    fn drop(&mut self) {
        self.0.mirror.end_serving();
        self.0.held.store(false, Ordering::Release);
    }
}

fn serve(
    root: &Path,
    remoted: &Path,
    cli: Option<PathBuf>,
    provisioned: Provisioned,
    running: &AtomicBool,
    ownership: &EndpointOwnership,
    refresh_facts: impl Fn(&str) -> Result<bool, String>,
) -> Result<(), String> {
    use std::os::unix::process::CommandExt;
    if !running.load(Ordering::SeqCst) {
        return Ok(());
    }
    let endpoint = ownership.begin(root)?;
    if !running.load(Ordering::SeqCst) {
        return Ok(());
    }
    let mut command = Command::new(remoted);
    command
        .arg("--state-root")
        .arg(root)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::inherit())
        .process_group(0);
    if std::env::var_os("CERULION_NETD_RELAY_DISABLED").is_some_and(|value| !value.is_empty()) {
        command.arg("--relay-disabled");
    }
    let mut child = OwnedRemoted(
        OwnedChild(
            command
                .spawn()
                .map_err(|error| format!("starting robot server: {error}"))?,
        ),
        remoted_stop_grace(),
    );
    tracing::info!(endpoint_id = %provisioned.endpoint_id, "registered robot server started");
    let outbound_socket = outbound_socket_path(root);
    let period = epoch_sync_period_from_env();
    let mut epoch_sync = cli.map(|cli| {
        EpochSync::new(
            cli,
            root.to_path_buf(),
            period,
            ownership.stop_grace,
            Instant::now(),
        )
    });
    let result = supervise_server(
        &mut child.0,
        &mut epoch_sync,
        running,
        &provisioned.endpoint_id,
        &outbound_socket,
        ownership.mirror.as_ref(),
        &refresh_facts,
    );
    // Tell a running revocation fetch the stop began, gracefully reap the
    // child, then finish the fetch before returning the shared endpoint and
    // restoring outgoing reader pins.
    if let Some(sync) = epoch_sync.as_mut() {
        sync.signal_stop();
    }
    drop(child);
    if let Some(sync) = epoch_sync.as_mut() {
        sync.stop();
    }
    drop(endpoint);
    result
}

fn outbound_socket_path(root: &Path) -> PathBuf {
    #[cfg(feature = "wan")]
    {
        crate::shared_endpoint::socket_path(root)
    }
    #[cfg(not(feature = "wan"))]
    {
        root.join("remoted/outbound.sock")
    }
}

fn outbound_socket_ready(socket: &Path) -> bool {
    std::os::unix::net::UnixStream::connect(socket).is_ok()
}

/// While `running`: watch the server child (its exit is an error), restore
/// retained outbound reader pins once the child's outbound socket admits work
/// (or once [`OUTBOUND_READY_TIMEOUT`] elapses), advance the revocation sync,
/// and refresh the LAN advertisement's endpoint facts until
/// [`FACT_REFRESH_WINDOW`] after `serving_ready` completes.
fn supervise_server(
    child: &mut OwnedChild,
    epoch_sync: &mut Option<EpochSync>,
    running: &AtomicBool,
    endpoint_id: &str,
    outbound_socket: &Path,
    mirror: &dyn crate::mirror::MirrorPlane,
    refresh_facts: &impl Fn(&str) -> Result<bool, String>,
) -> Result<(), String> {
    supervise_server_with_timing(
        child,
        epoch_sync,
        running,
        endpoint_id,
        outbound_socket,
        mirror,
        refresh_facts,
        FACT_REFRESH_WINDOW,
        FACT_REFRESH_INTERVAL,
    )
}

/// [`supervise_server`] with the fact refresh window and interval supplied by
/// the caller, so tests can drive a short window.
#[allow(clippy::too_many_arguments)]
fn supervise_server_with_timing(
    child: &mut OwnedChild,
    epoch_sync: &mut Option<EpochSync>,
    running: &AtomicBool,
    endpoint_id: &str,
    outbound_socket: &Path,
    mirror: &dyn crate::mirror::MirrorPlane,
    refresh_facts: &impl Fn(&str) -> Result<bool, String>,
    refresh_window: Duration,
    refresh_interval: Duration,
) -> Result<(), String> {
    let started = Instant::now();
    let mut refresh_deadline = started + refresh_window;
    let outbound_ready_deadline = started + OUTBOUND_READY_TIMEOUT;
    let mut next_refresh = started;
    let mut refresh_failed = false;
    let mut readers_migrated = false;
    while running.load(Ordering::SeqCst) {
        if let Some(status) = child.0.try_wait().map_err(|error| error.to_string())? {
            return Err(format!("robot server exited ({status})"));
        }
        let now = Instant::now();
        if !readers_migrated {
            let ready = !mirror.holds_outbound_readers() || outbound_socket_ready(outbound_socket);
            let timed_out = !ready && now >= outbound_ready_deadline;
            if ready || timed_out {
                readers_migrated = true;
                if timed_out {
                    tracing::warn!(
                        timeout_s = OUTBOUND_READY_TIMEOUT.as_secs(),
                        "remote outbound socket did not accept connections before deadline; \
                         restoring outbound readers now while robot ops plane remains available"
                    );
                }
                if let Err(error) = mirror.serving_ready() {
                    // The mirror controller queues retirement for affected holders after a
                    // bounded migration failure. Keep the live ops plane and its e-stop latch.
                    tracing::warn!(error = %error, "remote outbound reader migration failed; robot ops plane remains available");
                }
                refresh_deadline = Instant::now() + refresh_window;
            }
        }
        let now = Instant::now();
        if let Some(sync) = epoch_sync.as_mut() {
            sync.poll(now);
        }
        if !refresh_failed && now < refresh_deadline && now >= next_refresh {
            match refresh_facts(endpoint_id) {
                Ok(true) => {
                    tracing::info!(%endpoint_id, "robot endpoint facts refreshed in the LAN advertisement")
                }
                Ok(false) => {}
                Err(error) => {
                    refresh_failed = true;
                    tracing::warn!(error = %error, "robot endpoint facts refresh failed; LAN advertisement remains available");
                }
            }
            next_refresh = now + refresh_interval;
        }
        std::thread::sleep(if readers_migrated {
            POLL_INTERVAL
        } else {
            OUTBOUND_READY_POLL_INTERVAL
                .min(outbound_ready_deadline.saturating_duration_since(Instant::now()))
        });
    }
    Ok(())
}

/// The environment variable setting how often a serving robot fetches its own
/// revocation epoch, in whole seconds from 30 to 86400.
pub const EPOCH_SYNC_PERIOD_ENV: &str = "CERULION_NETD_EPOCH_SYNC_PERIOD_S";
/// The default fetch period. It bounds the revocation lag for a key that stays
/// away, at one HTTPS request per robot per period to the account service.
const DEFAULT_EPOCH_SYNC_PERIOD: Duration = Duration::from_secs(300);
/// The shortest accepted period: below it the fetch would run about as often as
/// the early fetch a connecting key already triggers.
const MIN_EPOCH_SYNC_PERIOD: Duration = Duration::from_secs(30);
/// The longest accepted period (one day).
const MAX_EPOCH_SYNC_PERIOD: Duration = Duration::from_secs(86_400);

/// The fetch period from an [`EPOCH_SYNC_PERIOD_ENV`] value: whole seconds
/// within the accepted range, else the 300 s default with a warning.
pub fn resolve_epoch_sync_period(env_value: Option<&str>) -> Duration {
    let Some(value) = env_value.map(str::trim).filter(|v| !v.is_empty()) else {
        return DEFAULT_EPOCH_SYNC_PERIOD;
    };
    match value.parse::<u64>().map(Duration::from_secs) {
        Ok(period) if (MIN_EPOCH_SYNC_PERIOD..=MAX_EPOCH_SYNC_PERIOD).contains(&period) => period,
        _ => {
            tracing::warn!(
                value = ?value,
                min_s = MIN_EPOCH_SYNC_PERIOD.as_secs(),
                max_s = MAX_EPOCH_SYNC_PERIOD.as_secs(),
                default_s = DEFAULT_EPOCH_SYNC_PERIOD.as_secs(),
                "{EPOCH_SYNC_PERIOD_ENV} is not whole seconds within min_s..=max_s; using default_s"
            );
            DEFAULT_EPOCH_SYNC_PERIOD
        }
    }
}

/// The fetch period this process's environment sets ([`EPOCH_SYNC_PERIOD_ENV`]).
fn epoch_sync_period_from_env() -> Duration {
    resolve_epoch_sync_period(std::env::var(EPOCH_SYNC_PERIOD_ENV).ok().as_deref())
}

/// The environment variable setting how long a netd shutdown (or the teardown
/// before a robot server restart) waits for a running revocation fetch to finish
/// before stopping it, in whole seconds from 5 to 120, counted from the SIGTERM
/// the teardown sends the fetch as it begins, after which the fetch starts no
/// session refresh or certificate renewal. A longer wait lets a session refresh
/// in flight publish its rotated token pair; it also lengthens a shutdown that
/// lands during a fetch. A shutdown with no fetch running, or with one that ends
/// sooner, does not wait. The wait overlaps the robot server's own stop; a fetch
/// still running once both have ended is stopped. netd's hard-exit deadline
/// (`CERULION_NETD_HARD_EXIT_MS`) is extended by this grace.
pub const EPOCH_SYNC_STOP_GRACE_ENV: &str = "CERULION_NETD_EPOCH_SYNC_STOP_GRACE_S";
/// What the stop grace adds to one account HTTP exchange: the worker's local
/// publication of the refreshed pair and its own exit after the exchange.
const EPOCH_SYNC_STOP_MARGIN: Duration = Duration::from_secs(5);
/// The default stop grace: one account HTTP exchange plus the margin.
const DEFAULT_EPOCH_SYNC_STOP_GRACE: Duration = Duration::from_secs(
    cerulion_discovery::robot_state::ACCOUNT_HTTP_TIMEOUT.as_secs()
        + EPOCH_SYNC_STOP_MARGIN.as_secs(),
);
/// The shortest accepted stop grace.
const MIN_EPOCH_SYNC_STOP_GRACE: Duration = Duration::from_secs(5);
/// The longest accepted stop grace: the bound on one whole fetch.
const MAX_EPOCH_SYNC_STOP_GRACE: Duration = EPOCH_SYNC_DEADLINE;
const _: () = assert!(
    DEFAULT_EPOCH_SYNC_STOP_GRACE.as_secs() >= MIN_EPOCH_SYNC_STOP_GRACE.as_secs()
        && DEFAULT_EPOCH_SYNC_STOP_GRACE.as_secs() <= MAX_EPOCH_SYNC_STOP_GRACE.as_secs()
);

/// The stop grace from an [`EPOCH_SYNC_STOP_GRACE_ENV`] value: whole seconds
/// within the accepted range, else the default with a warning.
pub fn resolve_epoch_sync_stop_grace(env_value: Option<&str>) -> Duration {
    let Some(value) = env_value.map(str::trim).filter(|v| !v.is_empty()) else {
        return DEFAULT_EPOCH_SYNC_STOP_GRACE;
    };
    match value.parse::<u64>().map(Duration::from_secs) {
        Ok(grace) if (MIN_EPOCH_SYNC_STOP_GRACE..=MAX_EPOCH_SYNC_STOP_GRACE).contains(&grace) => {
            grace
        }
        _ => {
            tracing::warn!(
                value = ?value,
                min_s = MIN_EPOCH_SYNC_STOP_GRACE.as_secs(),
                max_s = MAX_EPOCH_SYNC_STOP_GRACE.as_secs(),
                default_s = DEFAULT_EPOCH_SYNC_STOP_GRACE.as_secs(),
                "{EPOCH_SYNC_STOP_GRACE_ENV} is not whole seconds within min_s..=max_s; using default_s"
            );
            DEFAULT_EPOCH_SYNC_STOP_GRACE
        }
    }
}

/// The stop grace this process's environment sets ([`EPOCH_SYNC_STOP_GRACE_ENV`]).
fn epoch_sync_stop_grace_from_env() -> Duration {
    resolve_epoch_sync_stop_grace(std::env::var(EPOCH_SYNC_STOP_GRACE_ENV).ok().as_deref())
}
/// The bound on one revocation fetch: above the worker's own bound (a robot-proof
/// fetch bounded at 24 s, then a 30 s wait for the session refresh lock, a
/// 30 s refresh request and its 1 s save, and a 30 s access request: 115 s), so
/// the deadline never cuts a refresh in flight. The worker starts a
/// device-certificate renewal only in its first 15 s, and a renewal takes at most
/// 62 s.
const EPOCH_SYNC_DEADLINE: Duration = Duration::from_secs(120);
/// The shortest gap between two fetches started by connection requests: caps
/// the account-service load connecting keys can cause at 12 requests a minute.
const EPOCH_EARLY_FETCH_GAP: Duration = Duration::from_secs(5);
/// The first wait after a failed fetch, doubling per consecutive failure, so a
/// brief outage costs one short delay and a long one backs off.
const EPOCH_SYNC_FIRST_RETRY: Duration = Duration::from_secs(5);
/// The longest wait between failed fetches (the default period); fetching
/// never stops.
const EPOCH_SYNC_MAX_RETRY: Duration = Duration::from_secs(300);
/// The file remoted writes to ask for an early fetch
/// (`cerulion_remoted::epoch_pull::EPOCH_REQUEST_FILE`).
const EPOCH_REQUEST_FILE: &str = "epoch.request";
const REMOTED_SUBDIR: &str = "remoted";

/// The wait after `failures` consecutive failed fetches (at least 1), capped
/// at the configured `period`.
fn epoch_sync_delay(failures: u32, period: Duration) -> Duration {
    EPOCH_SYNC_FIRST_RETRY
        .saturating_mul(1u32 << failures.saturating_sub(1).min(16))
        .min(EPOCH_SYNC_MAX_RETRY)
        .min(period)
}

/// The robot's revocation sync: runs the hidden `robot-sync-epoch` worker at
/// start, every configured period ([`EPOCH_SYNC_PERIOD_ENV`]), and early (at most every
/// [`EPOCH_EARLY_FETCH_GAP`]) when remoted asks; backs off on failure. A
/// failure never stops the robot: remoted applies only a verified epoch.
struct EpochSync {
    cli: PathBuf,
    root: PathBuf,
    period: Duration,
    stop_grace: Duration,
    child: Option<(OwnedChild, Instant)>,
    next: Instant,
    last_start: Option<Instant>,
    failures: u32,
    /// When [`EpochSync::signal_stop`] signalled the running fetch.
    stop_signalled: Option<Instant>,
}

impl EpochSync {
    fn new(
        cli: PathBuf,
        root: PathBuf,
        period: Duration,
        stop_grace: Duration,
        now: Instant,
    ) -> Self {
        Self {
            cli,
            root,
            period,
            stop_grace,
            child: None,
            next: now,
            last_start: None,
            failures: 0,
            stop_signalled: None,
        }
    }

    /// Advance at `now`: reap a finished or overdue worker, honor a request,
    /// start the next fetch when due. Never blocks.
    fn poll(&mut self, now: Instant) {
        if let Some((child, deadline)) = &mut self.child {
            let finished = match child.0.try_wait() {
                Ok(Some(status)) => Some(status.success()),
                Ok(None) if now >= *deadline => Some(false),
                Ok(None) => None,
                Err(_) => Some(false),
            };
            match finished {
                None => return,
                Some(ok) => {
                    // Dropping the child kills an overdue worker and reaps it.
                    self.child = None;
                    self.finish(ok, now);
                }
            }
        }
        let request = self.root.join(REMOTED_SUBDIR).join(EPOCH_REQUEST_FILE);
        if std::fs::remove_file(&request).is_ok() && self.failures == 0 {
            let earliest = self
                .last_start
                .map_or(now, |last| last + EPOCH_EARLY_FETCH_GAP);
            self.next = self.next.min(earliest.max(now));
        }
        if now >= self.next {
            self.start(now);
        }
    }

    fn start(&mut self, now: Instant) {
        use std::os::unix::process::CommandExt;
        self.last_start = Some(now);
        let spawned = Command::new(&self.cli)
            .arg("robot-sync-epoch")
            .arg("--state-root")
            .arg(&self.root)
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::inherit())
            // Its own process group: a signal to netd's process group (a
            // terminal Ctrl-C) does not reach the worker, so only `stop` ends it.
            .process_group(0)
            .spawn();
        match spawned {
            Ok(child) => self.child = Some((OwnedChild(child), now + EPOCH_SYNC_DEADLINE)),
            Err(error) => {
                tracing::warn!(error = %error, "robot revocation sync could not start");
                self.finish(false, now);
            }
        }
    }

    /// The start of shutdown: send a running fetch SIGTERM, once, after which it
    /// starts no session refresh or certificate renewal; requests already sent,
    /// and requests that spend no token, may still run. The stop grace runs from
    /// here.
    fn signal_stop(&mut self) {
        if self.stop_signalled.is_some() {
            return;
        }
        let Some((child, _)) = self.child.as_mut() else {
            return;
        };
        if !matches!(child.0.try_wait(), Ok(None)) {
            return;
        }
        self.stop_signalled = Some(Instant::now());
        if let Err(error) = send_sigterm(child.0.id()) {
            tracing::warn!(
                error = %error,
                "could not tell the robot revocation sync that netd is stopping; waiting within its stop grace"
            );
        }
    }

    /// Shutdown: signal a running fetch ([`EpochSync::signal_stop`]) unless that
    /// was done, wait for it to exit until the stop grace after the signal, then
    /// stop it (dropping the child kills and reaps it). Returns as soon as the
    /// worker exits, and at once when none is running.
    fn stop(&mut self) {
        self.signal_stop();
        let Some((mut child, _)) = self.child.take() else {
            return;
        };
        let until = self.stop_signalled.take().unwrap_or_else(Instant::now) + self.stop_grace;
        while Instant::now() < until {
            if !matches!(child.0.try_wait(), Ok(None)) {
                return;
            }
            std::thread::sleep(POLL_INTERVAL);
        }
        drop(child);
    }

    fn finish(&mut self, ok: bool, now: Instant) {
        if ok {
            self.failures = 0;
            self.next = now + self.period;
        } else {
            self.failures = self.failures.saturating_add(1);
            let delay = epoch_sync_delay(self.failures, self.period);
            tracing::warn!(
                failures = self.failures,
                retry_in_s = delay.as_secs(),
                "robot revocation sync failed; the robot keeps its current access list"
            );
            self.next = now + delay;
        }
    }
}

struct OwnedChild(Child);

/// The remoted stop deadline, including a margin for its final log drain.
pub fn remoted_stop_grace() -> Duration {
    resolve_remoted_stop_grace(
        std::env::var("CERULION_REMOTED_HARD_EXIT_MS")
            .ok()
            .as_deref(),
    )
}

fn resolve_remoted_stop_grace(value: Option<&str>) -> Duration {
    let deadline = value
        .and_then(|value| value.trim().parse::<u64>().ok())
        .filter(|ms| *ms != 0)
        .map_or(Duration::from_secs(30), Duration::from_millis);
    deadline.saturating_add(Duration::from_millis(500))
}

struct OwnedRemoted(OwnedChild, Duration);

impl Drop for OwnedRemoted {
    fn drop(&mut self) {
        stop_remoted(&mut self.0, self.1, send_sigterm);
        // OwnedChild escalates only after the deadline, then reaps.
    }
}

fn send_sigterm(pid: u32) -> io::Result<()> {
    // Child ids are positive. Never turn an invalid id into a group signal.
    let pid = i32::try_from(pid)
        .ok()
        .and_then(rustix::process::Pid::from_raw)
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, "invalid owned child id"))?;
    rustix::process::kill_process(pid, rustix::process::Signal::TERM).map_err(Into::into)
}

fn stop_remoted(
    child: &mut OwnedChild,
    grace: Duration,
    signal: impl FnOnce(u32) -> io::Result<()>,
) {
    if matches!(child.0.try_wait(), Ok(Some(_))) {
        return;
    }
    let started = Instant::now();
    if let Err(error) = signal(child.0.id()) {
        tracing::error!(error = %error, "could not signal the owned remote server to stop gracefully; waiting within its stop deadline");
    }
    while started.elapsed() < grace {
        if matches!(child.0.try_wait(), Ok(Some(_))) {
            return;
        }
        std::thread::sleep(POLL_INTERVAL.min(grace.saturating_sub(started.elapsed())));
    }
    tracing::error!("owned remote server exceeded its graceful stop deadline");
}

impl Drop for OwnedChild {
    fn drop(&mut self) {
        if !matches!(self.0.try_wait(), Ok(Some(_))) {
            let _ = self.0.kill();
        }
        if let Err(error) = self.0.wait() {
            tracing::error!(error = %error, "could not reap the owned robot child");
        }
    }
}

fn run_json<T: serde::de::DeserializeOwned>(
    mut command: Command,
    stage: &str,
    deadline: Instant,
    running: &AtomicBool,
) -> Result<T, String> {
    if !running.load(Ordering::SeqCst) || Instant::now() >= deadline {
        return Err(format!(
            "{stage} cancelled or exceeded the bootstrap deadline"
        ));
    }
    command
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    let mut child = OwnedChild(
        command
            .spawn()
            .map_err(|error| format!("{stage}: {error}"))?,
    );
    let stdout = child
        .0
        .stdout
        .take()
        .ok_or_else(|| format!("{stage}: no result pipe"))?;
    let stderr = child
        .0
        .stderr
        .take()
        .ok_or_else(|| format!("{stage}: no error pipe"))?;
    let (error_sender, error_receiver) = mpsc::sync_channel(1);
    let error_reader = std::thread::Builder::new()
        .name("robot-bootstrap-error".into())
        .spawn(move || {
            let mut bytes = Vec::new();
            let result = stderr
                .take(MAX_RESULT_BYTES + 1)
                .read_to_end(&mut bytes)
                .map(|_| bytes);
            let _ = error_sender.send(result);
        })
        .map_err(|error| format!("{stage} error reader: {error}"))?;
    let (sender, receiver) = mpsc::sync_channel(1);
    // Both child entry points are leaf workers. A concurrent bounded reader
    // prevents pipe backpressure; dropping/killing the owned child closes its EOF.
    let reader = std::thread::Builder::new()
        .name("robot-bootstrap-result".into())
        .spawn(move || {
            let mut bytes = Vec::new();
            let result = stdout
                .take(MAX_RESULT_BYTES + 1)
                .read_to_end(&mut bytes)
                .map(|_| bytes);
            let _ = sender.send(result);
        })
        .map_err(|error| format!("{stage} result reader: {error}"))?;
    let status = wait_child(&mut child.0, stage, deadline, running);
    drop(child);
    // A cancelled leaf worker has been reaped above. Bound pipe cleanup too,
    // so shutdown cannot spend the remaining registration timeout waiting on I/O.
    let pipe_deadline = deadline.min(Instant::now() + Duration::from_millis(250));
    let output = receiver.recv_timeout(pipe_deadline.saturating_duration_since(Instant::now()));
    if output.is_ok() {
        reader
            .join()
            .map_err(|_| format!("{stage} result reader panicked"))?;
    }
    let errors =
        error_receiver.recv_timeout(pipe_deadline.saturating_duration_since(Instant::now()));
    if errors.is_ok() {
        error_reader
            .join()
            .map_err(|_| format!("{stage} error reader panicked"))?;
    }
    let status = status?;
    let bytes = output
        .map_err(|_| format!("{stage} result did not close before the bootstrap deadline"))?
        .map_err(|error| format!("{stage} result: {error}"))?;
    if !status.success() {
        let errors = errors
            .map_err(|_| format!("{stage} error pipe did not close before the bootstrap deadline"))?
            .map_err(|error| format!("{stage} error pipe: {error}"))?;
        let reason: String = String::from_utf8_lossy(&errors)
            .chars()
            .take(4096)
            .map(|character| {
                if character.is_control() || matches!(character, '\u{2028}' | '\u{2029}') {
                    ' '
                } else {
                    character
                }
            })
            .collect();
        return Err(format!("{stage} exited ({status}): {}", reason.trim()));
    }
    if bytes.len() as u64 > MAX_RESULT_BYTES {
        return Err(format!("{stage} result exceeded the size limit"));
    }
    serde_json::from_slice(&bytes)
        .map_err(|_| format!("{stage} returned an invalid machine result"))
}

fn wait_child(
    child: &mut Child,
    stage: &str,
    deadline: Instant,
    running: &AtomicBool,
) -> Result<ExitStatus, String> {
    loop {
        if let Some(status) = child
            .try_wait()
            .map_err(|error| format!("{stage}: {error}"))?
        {
            return Ok(status);
        }
        if !running.load(Ordering::SeqCst) || Instant::now() >= deadline {
            return Err(format!(
                "{stage} cancelled or exceeded the bootstrap deadline"
            ));
        }
        std::thread::sleep(POLL_INTERVAL);
    }
}

fn is_executable(path: &Path) -> bool {
    use std::os::unix::fs::PermissionsExt;
    std::fs::metadata(path)
        .is_ok_and(|meta| meta.is_file() && meta.permissions().mode() & 0o111 != 0)
}

fn resolve_sibling(
    name: &str,
    current: &Path,
    canonical: Option<&Path>,
    exists: impl Fn(&Path) -> bool,
) -> Result<PathBuf, String> {
    let mut tried = Vec::new();
    for executable in [Some(current), canonical].into_iter().flatten() {
        if let Some(path) = executable.parent().map(|parent| parent.join(name)) {
            if tried.contains(&path) {
                continue;
            }
            if exists(&path) {
                return Ok(path);
            }
            tried.push(path);
        }
    }
    Err(format!(
        "no executable {name} beside netd; tried {}",
        tried
            .iter()
            .map(|path| path.display().to_string())
            .collect::<Vec<_>>()
            .join(", ")
    ))
}

#[cfg(test)]
mod tests;
