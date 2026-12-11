// SPDX-License-Identifier: AGPL-3.0-only
use super::frame;
use cerulion_bag::{
    BagReader, FrameSpan, ProducerAttribution, ProducerRecord, FRAME_PRODUCERS_TOPIC,
};
use cerulion_core::wire::WIRE_HEADER_VERSION;
use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

fn failed(error: impl std::fmt::Display) -> String {
    error.to_string()
}

pub(super) struct Inputs {
    bag: BagReader,
    pub(super) frames: BTreeMap<(String, u32), FrameSpan>,
    pub(super) labels: BTreeMap<String, ([u8; 16], bool)>,
}

impl Inputs {
    pub(super) fn open(path: &Path, topics: &BTreeMap<&str, u64>) -> Result<Self, String> {
        let bag = BagReader::open(path).map_err(failed)?;
        if !bag.completeness().map_err(failed)?.is_finalized() {
            return Err("the graph input bag is incomplete".into());
        }
        let mut known = BTreeSet::new();
        let mut channels = BTreeMap::new();
        for channel in bag.channels().map_err(failed)? {
            channels.insert(channel.id, channel.topic.clone());
            let Some(&hash) = topics.get(channel.topic.as_str()) else {
                continue;
            };
            if !known.insert(channel.topic.clone())
                || !channel.descriptor.as_ref().is_some_and(|d| {
                    d.schema_hash == hash && d.wire_header_version == WIRE_HEADER_VERSION
                })
            {
                return Err(format!(
                    "ambiguous channel or incompatible recorded schema on {}",
                    channel.topic
                ));
            }
        }
        let mut frames = BTreeMap::new();
        let mut counts = BTreeMap::new();
        let mut walk = bag.user_frames_as_recorded().map_err(failed)?;
        while let Some((channel, span)) = walk.next_user_frame().map_err(failed)? {
            let topic = walk.topic(channel);
            let Some(&hash) = topics.get(topic) else {
                continue;
            };
            let h = frame(bag.frame(&span), hash, topic)?;
            *counts.entry(channel).or_insert(0u64) += 1;
            if frames
                .insert((topic.to_string(), h.sequence), span)
                .is_some()
            {
                return Err(format!(
                    "duplicate recorded wire sequence {} on {topic}",
                    h.sequence
                ));
            }
        }
        drop(walk);
        // A producer sidecar labels positions in one MCAP channel, not wire sequence numbers.
        let mut evidence = BTreeMap::<u16, (u128, u64, BTreeSet<u64>)>::new();
        for msg in bag
            .recover_messages_on_topic(FRAME_PRODUCERS_TOPIC)
            .map_err(failed)?
        {
            let rec = ProducerRecord::decode(&msg.map_err(failed)?.data).map_err(failed)?;
            let name = channels
                .get(&rec.channel_id)
                .ok_or("a producer label names an unknown channel")?;
            if !topics.contains_key(name.as_str()) {
                continue;
            }
            let count = counts.get(&rec.channel_id).copied().unwrap_or_default();
            if matches!(
                rec.attribution,
                ProducerAttribution::CatchUpPrefix { prefix_len: 0 }
            ) {
                continue;
            }
            let record = evidence
                .entry(rec.channel_id)
                .or_insert_with(|| (rec.publisher_id, 0, BTreeSet::new()));
            if rec.publisher_id == 0 || record.0 != rec.publisher_id {
                return Err(format!("multiple or unknown recorded writers on {name}"));
            }
            match rec.attribution {
                ProducerAttribution::FrameLabel { frame_index } if frame_index < count => {
                    record.2.insert(frame_index);
                }
                ProducerAttribution::CatchUpPrefix { prefix_len }
                    if prefix_len <= count && (record.1 == 0 || record.1 == prefix_len) =>
                {
                    record.1 = prefix_len;
                }
                _ => return Err(format!("invalid recorded producer label on {name}")),
            }
        }
        let mut labels: BTreeMap<_, _> = evidence
            .into_iter()
            .map(|(channel, (writer, prefix, singles))| {
                let complete = prefix + singles.range(prefix..).count() as u64 == counts[&channel];
                (channels[&channel].clone(), (writer.to_le_bytes(), complete))
            })
            .collect();
        if let Some(attachment) = bag
            .attachment(cerulion_bagd::RECORD_HEALTH_ATTACHMENT)
            .map_err(failed)?
        {
            let health: cerulion_bagd::RecordHealth =
                serde_json::from_slice(&attachment.data).map_err(failed)?;
            if health.version > cerulion_bagd::RECORD_HEALTH_VERSION
                || health.dropped_unwritten != 0
            {
                return Err("unsupported or incomplete graph recorder health stamp".into());
            }
            for (channel, name) in &channels {
                let Some(stats) = health
                    .topics
                    .get(name)
                    .filter(|_| topics.contains_key(name.as_str()))
                else {
                    continue;
                };
                let Some(stamp) = &stats.single_observed_writer else {
                    continue;
                };
                let id = u128::from_str_radix(stamp, 16)
                    .ok()
                    .filter(|id| *id != 0 && stamp.len() == 32)
                    .ok_or_else(|| format!("invalid recorded writer identity on {name}"))?
                    .to_le_bytes();
                if crate::bag_cmd::classify_loss(Some(stats)) != crate::bag_cmd::LossReading::Clean
                    || counts.get(channel) != Some(&stats.frames_recorded)
                    || labels
                        .insert(name.clone(), (id, true))
                        .is_some_and(|(previous, _)| previous != id)
                {
                    return Err(format!(
                        "bag attribution disagrees with its recorded frames on {name}"
                    ));
                }
            }
        }
        Ok(Self {
            bag,
            frames,
            labels,
        })
    }

    pub(super) fn get(&self, topic: &str, seq: u32) -> Option<&[u8]> {
        self.frames
            .get(&(topic.to_string(), seq))
            .map(|s| self.bag.frame(s))
    }
}
