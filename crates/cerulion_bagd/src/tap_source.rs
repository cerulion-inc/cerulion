// SPDX-License-Identifier: AGPL-3.0-only
//! Whose frames a discovered tap may record.
//!
//! The source of a discovered topic is decided once and a tap is never
//! reopened. [`SourceGate`] is the whole state machine:
//!
//! ```text
//! Undecided -> Local       a local publisher is attached under our lease
//!           -> RunIngress  the run's own network ingress is attached
//!           -> End         a network mirror was seen, or no proof in time
//! RunIngress -> End        any other publisher is attached
//! Local                    final: the lease refuses mirrors
//! ```
//!
//! An injector states its role in its publisher's own port name, so identity
//! never rests on the markers of a topic, which several publishers can share.
//!
//! Publishers change between drive passes and a queue can hold frames of one
//! that left, so a frame is recorded only if its own publisher was proven.

use std::time::{Duration, Instant};

use cerulion_core::transport::mirror_origin::LocalObservationLease;
use cerulion_core::transport::subscriber::OwnedInboundSample;
use cerulion_core::transport::{PublisherRole, TeardownWait, TransportManager};

/// How often a tap whose source is not proven yet looks again.
const RETRY_INTERVAL: Duration = Duration::from_millis(50);

/// How long an attached publisher may stay unproven before the tap ends. An
/// ingress restart overlaps its predecessor for far less.
const PROOF_LIMIT: Duration = Duration::from_secs(2);

/// Visits every publisher attached to the topic right now, with its role.
pub(crate) type Publishers<'a> = dyn Fn(&mut dyn FnMut(u128, PublisherRole)) + 'a;

enum State {
    Undecided,
    /// Every publisher proven to be the run's own ingress so far.
    RunIngress(Vec<u128>),
    Local {
        /// Refuses a mirror of this topic until the tap closes.
        _lease: Box<LocalObservationLease>,
        /// The publishers seen under the lease, while frames queued before it
        /// may be left. `None` once the queue was empty: all frames are local.
        backlog: Option<Vec<u128>>,
    },
}

/// What to do with one frame.
pub(crate) enum Verdict {
    Record,
    /// Its publisher left before it was proven: never recorded, always counted.
    Lost,
    /// Its publisher is attached and may still be proven.
    Wait,
    End(End),
}

/// Why a tap ends for the rest of the recording.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum Why {
    /// A network mirror was seen before the source was decided.
    MirrorSeen,
    /// The recording lost a source it had or could not prove one.
    Gap(String),
}

#[derive(Debug)]
pub(crate) struct End {
    pub(crate) why: Why,
    /// The mirrors attached at the end. Their frames were never this
    /// recording's to lose.
    mirrors: Vec<u128>,
}

pub(crate) struct SourceGate {
    state: State,
    /// The frame that waits for its publisher's proof. The drain stops behind it.
    pub(crate) parked: Option<OwnedInboundSample>,
    unproven_since: Option<Instant>,
    retry_at: Option<Instant>,
}

impl SourceGate {
    pub(crate) fn new() -> Self {
        Self {
            state: State::Undecided,
            parked: None,
            unproven_since: None,
            retry_at: None,
        }
    }

    pub(crate) fn is_decided(&self) -> bool {
        !matches!(self.state, State::Undecided)
    }

    /// Judge a frame of publisher `origin`.
    pub(crate) fn judge(
        &mut self,
        mgr: &TransportManager,
        topic: &str,
        publishers: &Publishers<'_>,
        origin: u128,
    ) -> Verdict {
        if self.trusts(origin) {
            return Verdict::Record;
        }
        if let Some(end) = self.look(mgr, topic, publishers) {
            return Verdict::End(end);
        }
        if self.trusts(origin) {
            return Verdict::Record;
        }
        let mut attached = false;
        publishers(&mut |id, _| attached |= id == origin);
        if attached {
            Verdict::Wait
        } else {
            Verdict::Lost
        }
    }

    /// The queue was just seen empty. Proves publishers that sent nothing yet,
    /// so a frame they send before they leave is still known.
    pub(crate) fn queue_empty(
        &mut self,
        mgr: &TransportManager,
        topic: &str,
        publishers: &Publishers<'_>,
    ) -> Option<End> {
        if let State::Local { backlog, .. } = &mut self.state {
            *backlog = None;
            return None;
        }
        self.look(mgr, topic, publishers)
    }

    /// Whether publisher `origin` is proven. Looks at nothing new.
    pub(crate) fn trusts(&self, origin: u128) -> bool {
        match &self.state {
            State::Undecided => false,
            State::RunIngress(ours) => ours.contains(&origin),
            State::Local { backlog, .. } => backlog.as_ref().is_none_or(|b| b.contains(&origin)),
        }
    }

    /// [`Self::step`], paced and bounded while it cannot decide.
    fn look(
        &mut self,
        mgr: &TransportManager,
        topic: &str,
        publishers: &Publishers<'_>,
    ) -> Option<End> {
        let now = Instant::now();
        if self.retry_at.is_some_and(|t| now < t) {
            return None;
        }
        match self.step(mgr, topic, publishers) {
            Ok(end) => {
                self.unproven_since = None;
                self.retry_at = None;
                end
            }
            Err(error) => {
                let since = *self.unproven_since.get_or_insert(now);
                self.retry_at = Some(now + RETRY_INTERVAL);
                (now.duration_since(since) >= PROOF_LIMIT).then(|| End::gap(error))
            }
        }
    }

    /// Look once at the attached publishers. `Err` if they cannot be told
    /// apart yet.
    pub(crate) fn step(
        &mut self,
        mgr: &TransportManager,
        topic: &str,
        publishers: &Publishers<'_>,
    ) -> Result<Option<End>, String> {
        let mut all_proven = true;
        publishers(&mut |id, _| all_proven &= self.trusts(id));
        if all_proven {
            return Ok(None);
        }
        if let State::Local { backlog, .. } = &mut self.state {
            // Nothing but a local publisher can attach under the lease.
            if let Some(ours) = backlog {
                ours.extend(with_role(publishers, PublisherRole::Unmarked));
            }
            return Ok(None);
        }
        let mirrors = with_role(publishers, PublisherRole::NetworkMirror);
        if !mirrors.is_empty() {
            let had_ingress = matches!(self.state, State::RunIngress(_))
                || !with_role(publishers, PublisherRole::RunIngress).is_empty();
            let why = if had_ingress {
                Why::Gap(
                    "a network mirror was seen on the topic of the run's own network ingress"
                        .into(),
                )
            } else {
                Why::MirrorSeen
            };
            return Ok(Some(End { why, mirrors }));
        }
        let ingress = with_role(publishers, PublisherRole::RunIngress);
        let others = with_role(publishers, PublisherRole::Unmarked);
        match &mut self.state {
            State::RunIngress(ours) => ours.extend(ingress),
            _ if !ingress.is_empty() => self.state = State::RunIngress(ingress),
            _ => {}
        }
        if others.is_empty() {
            return Ok(None);
        }
        if matches!(self.state, State::RunIngress(_)) {
            return Ok(Some(End::gap(
                "another publisher took or shares the topic of the run's own network ingress",
            )));
        }
        if mgr
            .is_network_mirror(topic, TeardownWait::Never)
            .map_err(|e| e.to_string())?
        {
            return Err("a network injector holds it and none of its publishers says so".into());
        }
        let lease = mgr
            .acquire_local_topic_lease(topic)
            .map_err(|e| e.to_string())?;
        // Kept only for a publisher attached under it: a lease without one
        // would refuse the ingress a subscriber waits for.
        let under = with_role(publishers, PublisherRole::Unmarked);
        if !under.is_empty() {
            self.state = State::Local {
                _lease: Box::new(lease),
                backlog: Some(under),
            };
        }
        Ok(None)
    }
}

fn with_role(publishers: &Publishers<'_>, role: PublisherRole) -> Vec<u128> {
    let mut ids = Vec::new();
    publishers(&mut |id, r| {
        if r == role {
            ids.push(id);
        }
    });
    ids
}

impl End {
    fn gap(why: impl Into<String>) -> Self {
        Self {
            why: Why::Gap(why.into()),
            mirrors: Vec::new(),
        }
    }

    pub(crate) fn saw_mirror(&self) -> bool {
        !self.mirrors.is_empty()
    }

    /// Whether an unproven frame of `origin` is a loss.
    pub(crate) fn loses(&self, origin: u128) -> bool {
        !self.mirrors.contains(&origin)
    }
}

impl std::fmt::Display for Why {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::MirrorSeen => f.write_str("a network mirror was seen on this topic"),
            Self::Gap(why) => write!(
                f,
                "recording of this topic ended because its source could not be proven: {why}"
            ),
        }
    }
}

/// Whether a topic that is not tapped yet has a network mirror on it, and
/// nothing of the run's own to lose. The gate judges a topic that has both.
pub(crate) fn mirror_seen(mgr: &TransportManager, topic: &str) -> Result<bool, String> {
    mgr.topic_publisher_roles(topic)
        .map(|roles| {
            roles.contains(&PublisherRole::NetworkMirror)
                && !roles.contains(&PublisherRole::RunIngress)
        })
        .map_err(|e| e.to_string())
}
