// SPDX-License-Identifier: AGPL-3.0-only
use std::collections::BTreeMap;

use cerulion_bag::BagReader;
use serde::{Deserialize, Serialize};

use super::{EntityId, OutputKind, OutputRec, Record};

pub(super) const NAME: &str = "rdl/publish-origins.v1.json";

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Run {
    first: u64,
    count: u64,
    writer: [u8; 16],
    sequence: u32,
}

#[derive(Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Publisher {
    outputs: u64,
    runs: Vec<Run>,
}

#[derive(Default, Serialize, Deserialize)]
pub(super) struct Origins(BTreeMap<EntityId, Publisher>);

impl Origins {
    pub(super) fn observe(&mut self, out: &OutputRec) {
        if out.kind != OutputKind::Publish {
            return;
        }
        let stream = self.0.entry(out.entity).or_default();
        let first = stream.outputs;
        stream.outputs += 1;
        let Some((writer, sequence)) = out.origin else {
            return;
        };
        if let Some(last) = stream.runs.last_mut() {
            if last.first + last.count == first
                && last.writer == writer
                && u64::from(last.sequence) + last.count == u64::from(sequence)
            {
                last.count += 1;
                return;
            }
        }
        stream.runs.push(Run {
            first,
            count: 1,
            writer,
            sequence,
        });
    }

    pub(super) fn encode(&self) -> Result<Option<Vec<u8>>, String> {
        (!self.0.is_empty())
            .then(|| serde_json::to_vec(self).map_err(|e| e.to_string()))
            .transpose()
    }

    pub(super) fn load(reader: &BagReader, records: &mut [Record]) -> Result<(), String> {
        let mut attachments = reader
            .attachments()
            .map_err(|e| e.to_string())?
            .into_iter()
            .filter(|a| a.name == NAME);
        let Some(data) = attachments.next() else {
            return Ok(());
        };
        if attachments.next().is_some() || data.media_type != "application/json" {
            return Err("ambiguous or invalid recorded publish-origin attachment".into());
        }
        let origins: Self = serde_json::from_slice(&data.data)
            .map_err(|e| format!("invalid recorded publish origins: {e}"))?;
        let mut positions = BTreeMap::<EntityId, (u64, usize)>::new();
        for (&id, stream) in &origins.0 {
            let mut previous = 0;
            for run in &stream.runs {
                let end = run
                    .first
                    .checked_add(run.count)
                    .filter(|&end| end <= stream.outputs);
                if run.count == 0
                    || run.writer == [0; 16]
                    || run.first < previous
                    || u64::from(run.sequence)
                        .checked_add(run.count - 1)
                        .is_none_or(|n| n > u64::from(u32::MAX))
                    || end.is_none()
                {
                    return Err(format!(
                        "invalid recorded wire sequence run for publisher {id}"
                    ));
                }
                previous = end.expect("validated run");
            }
        }
        for r in records {
            let Record::Output(out) = r else { continue };
            if out.kind != OutputKind::Publish {
                continue;
            }
            let stream = origins.0.get(&out.entity).ok_or_else(|| {
                format!("publish-origin attachment omits publisher {}", out.entity)
            })?;
            let (ordinal, run_ix) = positions.entry(out.entity).or_default();
            if let Some(run) = stream.runs.get(*run_ix) {
                if *ordinal >= run.first {
                    if !out.has_payload || out.ret != 0 {
                        return Err("origin attached to an unsuccessful publish".into());
                    }
                    let offset = (*ordinal - run.first) as u32;
                    out.origin = Some((run.writer, run.sequence + offset));
                    if *ordinal + 1 == run.first + run.count {
                        *run_ix += 1
                    }
                }
            }
            *ordinal += 1;
        }
        if origins
            .0
            .iter()
            .any(|(id, p)| positions.get(id).map(|(n, _)| *n) != Some(p.outputs))
        {
            return Err("publish-origin count disagrees with the recorded output stream".into());
        }
        Ok(())
    }
}
