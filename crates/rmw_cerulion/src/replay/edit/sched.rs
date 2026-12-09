use std::time::Instant;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Phase {
    Starting,
    Playing,
    ClockQueued { key: usize, until: Instant },
    TimerCheck { clock_thread: u32, until: Instant },
    Draining { until: Instant },
    Done,
}

#[derive(Clone, Copy)]
pub(super) struct Token {
    pub thread: u32,
    pub until: Instant,
    pub clock_taken: bool,
}

pub(super) struct Sched {
    pub phase: Phase,
    pub token: Option<Token>,
}

pub(super) struct World {
    pub now: Instant,
    pub thread: u32,
    pub clock_only: bool,
    pub split_clock: bool,
    pub holds_gil: bool,
    pub settled: bool,
    pub advance: bool,
    pub more: bool,
    pub ready: bool,
    pub pending: bool,
    pub guards_triggered: bool,
    pub expired: bool,
}

#[derive(Debug, PartialEq, Eq)]
pub(super) enum Decision {
    Start,
    Advance,
    Ready,
    CheckTimers,
    ExpireClock(usize),
    BeginDrain,
    DropPending,
    Finish,
    Timeout,
    Park,
    Watchdog,
    Done,
}

pub(super) fn decide(sched: &Sched, world: &World) -> Decision {
    use Decision as D;

    if sched.phase == Phase::Done {
        return D::Done;
    }
    if let Some(token) = sched.token {
        return if world.now >= token.until {
            D::Watchdog
        } else if world.holds_gil {
            D::Timeout
        } else {
            D::Park
        };
    }
    let idle = if world.expired { D::Timeout } else { D::Park };
    match sched.phase {
        Phase::Starting if world.settled => D::Start,
        Phase::Starting if world.ready => D::Ready,
        Phase::Starting => idle,
        Phase::ClockQueued { key, until } if world.now >= until => D::ExpireClock(key),
        Phase::ClockQueued { .. } if world.ready => D::Ready,
        Phase::ClockQueued { .. } => idle,
        Phase::Playing if !world.more => D::BeginDrain,
        Phase::Playing if world.advance || !world.ready => D::Advance,
        Phase::Playing => D::Ready,
        Phase::TimerCheck {
            clock_thread,
            until,
        } if world.now >= until
            || !world.split_clock
            || (!world.clock_only && world.thread != clock_thread) =>
        {
            D::CheckTimers
        }
        Phase::TimerCheck { .. } => idle,
        Phase::Draining { until } if world.pending && world.now >= until => D::DropPending,
        Phase::Draining { .. } if world.ready => D::Ready,
        Phase::Draining { .. } if world.pending || world.guards_triggered => idle,
        Phase::Draining { .. } => D::Finish,
        Phase::Done => D::Done,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    #[test]
    fn scheduling_uses_clock_turns_and_live_readiness() {
        let now = Instant::now();
        let until = now + Duration::from_secs(1);
        let mut world = World {
            now,
            thread: 2,
            clock_only: false,
            split_clock: true,
            holds_gil: false,
            settled: true,
            advance: true,
            more: true,
            ready: true,
            pending: true,
            guards_triggered: false,
            expired: false,
        };
        let rows = [
            (Phase::Starting, Decision::Start),
            (Phase::Playing, Decision::Advance),
            (Phase::ClockQueued { key: 99, until }, Decision::Ready),
            (
                Phase::TimerCheck {
                    clock_thread: 1,
                    until,
                },
                Decision::CheckTimers,
            ),
            (Phase::Draining { until }, Decision::Ready),
            (Phase::Done, Decision::Done),
        ];
        for (phase, want) in rows {
            assert_eq!(decide(&Sched { phase, token: None }, &world), want);
        }
        world.thread = 1;
        world.clock_only = true;
        let timer = Sched {
            phase: Phase::TimerCheck {
                clock_thread: 1,
                until,
            },
            token: None,
        };
        assert_eq!(decide(&timer, &world), Decision::Park);
        world.split_clock = false;
        assert_eq!(decide(&timer, &world), Decision::CheckTimers);
    }

    #[test]
    fn token_watchdog_and_mailbox_deadlines_are_bounded() {
        let now = Instant::now();
        let mut world = World {
            now,
            thread: 2,
            clock_only: false,
            split_clock: true,
            holds_gil: false,
            settled: false,
            advance: false,
            more: false,
            ready: false,
            pending: true,
            guards_triggered: false,
            expired: true,
        };
        let mut sched = Sched {
            phase: Phase::Playing,
            token: Some(Token {
                thread: 1,
                until: now + Duration::from_secs(1),
                clock_taken: true,
            }),
        };
        assert_eq!(decide(&sched, &world), Decision::Park);
        world.holds_gil = true;
        assert_eq!(decide(&sched, &world), Decision::Timeout);
        world.now += Duration::from_secs(1);
        assert_eq!(decide(&sched, &world), Decision::Watchdog);
        sched.token = None;
        sched.phase = Phase::ClockQueued {
            key: 17,
            until: now,
        };
        assert_eq!(decide(&sched, &world), Decision::ExpireClock(17));
        sched.phase = Phase::Draining { until: now };
        assert_eq!(decide(&sched, &world), Decision::DropPending);
        world.pending = false;
        world.guards_triggered = true;
        assert_eq!(decide(&sched, &world), Decision::Timeout);
        world.guards_triggered = false;
        assert_eq!(decide(&sched, &world), Decision::Finish);
    }
}

#[cfg(test)]
mod additional_tests {
    use super::*;
    use std::time::Duration;

    #[test]
    fn idle_and_zero_timeout_waits_keep_their_boundaries() {
        let now = Instant::now();
        let mut world = World {
            now,
            thread: 1,
            clock_only: true,
            split_clock: true,
            holds_gil: false,
            settled: false,
            advance: false,
            more: true,
            ready: false,
            pending: false,
            guards_triggered: false,
            expired: false,
        };
        let mut sched = Sched {
            phase: Phase::Starting,
            token: None,
        };
        assert_eq!(decide(&sched, &world), Decision::Park);
        world.expired = true;
        assert_eq!(decide(&sched, &world), Decision::Timeout);
        world.ready = true;
        assert_eq!(decide(&sched, &world), Decision::Ready);
        sched.phase = Phase::Playing;
        assert_eq!(decide(&sched, &world), Decision::Ready);
        world.more = false;
        assert_eq!(decide(&sched, &world), Decision::BeginDrain);
        world.ready = false;
        sched.phase = Phase::ClockQueued {
            key: 7,
            until: now + Duration::from_secs(1),
        };
        assert_eq!(decide(&sched, &world), Decision::Timeout);
        sched.phase = Phase::TimerCheck {
            clock_thread: 1,
            until: now,
        };
        assert_eq!(decide(&sched, &world), Decision::CheckTimers);
        sched.phase = Phase::Draining {
            until: now + Duration::from_secs(1),
        };
        world.expired = false;
        world.pending = true;
        assert_eq!(decide(&sched, &world), Decision::Park);
    }
}
