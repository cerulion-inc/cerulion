// SPDX-License-Identifier: AGPL-3.0-only
//! Whose frames a discovered tap may record.
//!
//! The source of a discovered topic is decided once and a tap is never
//! reopened. [`SourceGate`] is the whole state machine:
//!
//! ```text
//! Undecided -> Local       a local publisher is attached under our lease
//!           -> RunIngress  every publisher is the run's own network ingress
//!           -> End         a network mirror was seen, or no proof in time
//! RunIngress -> End        another publisher that is not the run's ingress
//! Local                    final: the lease refuses mirrors
//! ```
//!
//! Publishers change between drive passes and a queue can hold frames of one
//! that left, so a frame is recorded only if its own publisher was proven.

use std::time::{Duration, Instant};

use cerulion_core::transport::mirror_origin::LocalObservationLease;
use cerulion_core::transport::subscriber::OwnedInboundSample;
use cerulion_core::transport::{TeardownWait, TransportManager};

/// How often a tap whose source is not proven yet looks again.
const RETRY_INTERVAL: Duration = Duration::from_millis(50);

/// How long an attached publisher may stay unproven before the tap ends. An
/// ingress restart overlaps its predecessor for far less.
const PROOF_LIMIT: Duration = Duration::from_secs(2);

/// Visits the id of every publisher attached to the topic right now.
pub(crate) type PublisherIds<'a> = dyn Fn(&mut dyn FnMut(u128)) + 'a;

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
#[derive(Debug, PartialEq, Eq)]
pub(crate) enum End {
    /// A network mirror was seen before any publisher was proven. `only` is its
    /// publisher when no other one was attached.
    MirrorSeen { only: Option<u128> },
    /// The run's ingress was replaced, or no proof arrived in time.
    Unproven(String),
}

/// The attached publishers of a topic, by what their markers prove.
enum Attached {
    Nobody,
    Local(Box<LocalObservationLease>, Vec<u128>),
    RunIngress(Vec<u128>),
    Mirror(Vec<u128>),
}

pub(crate) struct SourceGate {
    state: State,
    /// The frame that waits for its publisher's proof. The drain stops behind it.
    pub(crate) parked: Option<OwnedInboundSample>,
    unproven_since: Option<Instant>,
    retry_at: Option<Instant>,
}

impl SourceGate {
    /// Look at a topic once, with the tap's subscriber already open.
    pub(crate) fn open(
        mgr: &TransportManager,
        topic: &str,
        ids: &PublisherIds<'_>,
    ) -> Result<Self, String> {
        let mut gate = Self {
            state: State::Undecided,
            parked: None,
            unproven_since: None,
            retry_at: None,
        };
        match gate.step(mgr, topic, ids)? {
            None => Ok(gate),
            Some(end) => Err(end.to_string()),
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
        ids: &PublisherIds<'_>,
        origin: u128,
    ) -> Verdict {
        if self.trusts(origin) {
            return Verdict::Record;
        }
        if let Some(end) = self.look(mgr, topic, ids) {
            return Verdict::End(end);
        }
        if self.trusts(origin) {
            return Verdict::Record;
        }
        let mut attached = false;
        ids(&mut |id| attached |= id == origin);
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
        ids: &PublisherIds<'_>,
    ) -> Option<End> {
        if let State::Local { backlog, .. } = &mut self.state {
            *backlog = None;
            return None;
        }
        self.look(mgr, topic, ids)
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
    fn look(&mut self, mgr: &TransportManager, topic: &str, ids: &PublisherIds<'_>) -> Option<End> {
        let now = Instant::now();
        if self.retry_at.is_some_and(|t| now < t) {
            return None;
        }
        match self.step(mgr, topic, ids) {
            Ok(end) => {
                self.unproven_since = None;
                self.retry_at = None;
                end
            }
            Err(error) => {
                let since = *self.unproven_since.get_or_insert(now);
                self.retry_at = Some(now + RETRY_INTERVAL);
                (now.duration_since(since) >= PROOF_LIMIT).then_some(End::Unproven(error))
            }
        }
    }

    fn step(
        &mut self,
        mgr: &TransportManager,
        topic: &str,
        ids: &PublisherIds<'_>,
    ) -> Result<Option<End>, String> {
        let mut unproven = false;
        ids(&mut |id| unproven |= !self.trusts(id));
        if !unproven {
            return Ok(None);
        }
        if let State::Local { backlog, .. } = &mut self.state {
            // Nothing but a local publisher can attach under the lease.
            if let Some(ours) = backlog {
                ids(&mut |id| {
                    if !ours.contains(&id) {
                        ours.push(id);
                    }
                });
            }
            return Ok(None);
        }
        let attached = attached(mgr, topic, ids)?;
        Ok(match (&mut self.state, attached) {
            (_, Attached::Nobody) => None,
            (State::RunIngress(ours), Attached::RunIngress(now)) => {
                for id in now {
                    if !ours.contains(&id) {
                        ours.push(id);
                    }
                }
                None
            }
            (State::RunIngress(_), _) => Some(End::Unproven(
                "the run's own network ingress was replaced by another publisher".into(),
            )),
            (_, Attached::RunIngress(ours)) => {
                self.state = State::RunIngress(ours);
                None
            }
            (_, Attached::Local(lease, ours)) => {
                self.state = State::Local {
                    _lease: lease,
                    backlog: Some(ours),
                };
                None
            }
            (_, Attached::Mirror(seen)) => Some(End::MirrorSeen {
                only: (seen.len() == 1).then(|| seen[0]),
            }),
        })
    }
}

impl End {
    /// Whether an unproven frame of `origin` is a loss. A mirror's own frames
    /// were never this recording's to lose.
    pub(crate) fn loses(&self, origin: u128) -> bool {
        !matches!(self, Self::MirrorSeen { only: Some(id) } if *id == origin)
    }
}

impl std::fmt::Display for End {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::MirrorSeen { .. } => f.write_str("a network mirror was seen on this topic"),
            Self::Unproven(why) => write!(
                f,
                "recording of this topic ended because its source could not be proven: {why}"
            ),
        }
    }
}

/// An injector holds its markers from before its publisher attaches until after
/// it detaches, so markers read between two equal publisher lists cover them.
fn attached(
    mgr: &TransportManager,
    topic: &str,
    ids: &PublisherIds<'_>,
) -> Result<Attached, String> {
    let list = || {
        let mut all = Vec::new();
        ids(&mut |id| all.push(id));
        all
    };
    let before = list();
    if before.is_empty() {
        return Ok(Attached::Nobody);
    }
    let injectors = mgr
        .network_injectors(topic, TeardownWait::Never)
        .map_err(|e| e.to_string())?;
    if injectors.total == 0 {
        let lease = mgr
            .acquire_local_topic_lease(topic)
            .map_err(|e| e.to_string())?;
        // Kept only for a publisher attached under it: a lease without one
        // would refuse the ingress a subscriber waits for.
        let under = list();
        return Ok(if under.is_empty() {
            Attached::Nobody
        } else {
            Attached::Local(Box::new(lease), under)
        });
    }
    if list() != before {
        return Err("its publishers are changing".into());
    }
    if injectors.run_owned == 0 {
        return Ok(Attached::Mirror(before));
    }
    if injectors.run_owned == injectors.total && before.len() == injectors.total {
        return Ok(Attached::RunIngress(before));
    }
    Err("the run's network ingress shares it with another publisher".into())
}

/// Whether a topic that is not tapped yet has a network mirror on it.
pub(crate) fn mirror_seen(mgr: &TransportManager, topic: &str) -> Result<bool, String> {
    let injectors = mgr
        .network_injectors(topic, TeardownWait::Never)
        .map_err(|e| e.to_string())?;
    if injectors.total == injectors.run_owned {
        return Ok(false);
    }
    // A marker with no publisher is an injector that starts or stops. The tap
    // decides once a publisher is attached.
    let publishers = mgr.topic_publisher_ids(topic).map_err(|e| e.to_string())?;
    if publishers.is_empty() {
        return Ok(false);
    }
    if injectors.run_owned == 0 {
        return Ok(true);
    }
    Err("the run's network ingress shares it with another publisher".into())
}
