use std::collections::{BTreeMap, HashMap};

use super::super::gate::GraphAnswers;
use super::super::log::{GraphQuery, GraphRec, Record};
use crate::ffi::RMW_RET_OK;

/// The original take on the calling executor owns its callback's observations.
/// Another executor can enter wait between a take and a graph query.
pub(super) fn callback_queries(
    records: &[Record],
) -> Result<BTreeMap<Option<u64>, GraphAnswers>, String> {
    let mut answers = BTreeMap::<_, GraphAnswers>::new();
    let mut owners = BTreeMap::new();
    let mut startup_threads = HashMap::new();
    let mut started = false;
    for record in records {
        match record {
            Record::Wait(w) => {
                owners.remove(&w.thread);
            }
            Record::Take(t) if t.taken && t.ret == RMW_RET_OK => {
                started = true;
                owners.insert(t.thread, t.k);
            }
            Record::Take(t) => {
                owners.remove(&t.thread);
            }
            Record::Graph(g) => {
                let cause = owners.get(&g.thread).copied();
                if cause.is_none() {
                    if started {
                        continue;
                    }
                    if startup_threads
                        .insert((g.query, &g.name), g.thread)
                        .is_some_and(|t| t != g.thread)
                    {
                        return Err(format!(
                            "ambiguous startup graph query {:?} on {}",
                            g.query, g.name
                        ));
                    }
                }
                answers.entry(cause).or_default().push(g.clone());
            }
            _ => {}
        }
    }
    Ok(answers)
}

#[derive(Default)]
pub(super) struct GraphStateAtK(HashMap<GraphQuery, BTreeMap<String, Vec<Observation>>>);

struct Observation {
    k: u64,
    ret: i32,
    count: u64,
}

impl GraphStateAtK {
    pub(super) fn insert(&mut self, record: GraphRec) {
        self.0
            .entry(record.query)
            .or_default()
            .entry(record.name)
            .or_default()
            .push(Observation {
                k: record.k,
                ret: record.ret,
                count: record.answer,
            });
    }

    pub(super) fn at(&self, k: u64, query: GraphQuery, name: &str) -> Option<(i32, u64)> {
        let history = self.0.get(&query)?.get(name)?;
        let next = history.partition_point(|value| value.k <= k);
        let last = history.get(next.checked_sub(1)?)?;
        Some((last.ret, last.count))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn repeated_queries_use_the_latest_observation_without_borrowing_future_values() {
        let mut state = GraphStateAtK::default();
        let query = GraphQuery::CountPublishers;
        for (k, ret, answer) in [(5, 0, 2), (12, 0, 4), (15, 1, 0)] {
            state.insert(GraphRec {
                k,
                thread: 0,
                query,
                name: "/a".into(),
                ret,
                answer,
            });
        }
        for (k, want) in [
            (0, None),
            (4, None),
            (5, Some((0, 2))),
            (11, Some((0, 2))),
            (11, Some((0, 2))),
            (12, Some((0, 4))),
            (100, Some((1, 0))),
        ] {
            assert_eq!(state.at(k, query, "/a"), want);
        }
        assert_eq!(state.at(12, GraphQuery::CountSubscribers, "/a"), None);
        assert_eq!(state.at(12, query, "/b"), None);
    }
}
