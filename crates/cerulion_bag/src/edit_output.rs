// SPDX-License-Identifier: AGPL-3.0-only
//! Output capture shared by single-process and graph edit replay.

use std::collections::BTreeMap;
use std::fs::OpenOptions;
use std::path::Path;

use crate::{BagWriter, BagWriterConfig, FileSink, TopicSchema};
use cerulion_core::wire::{StepTag, WireHeader};
use serde::Serialize;

#[derive(Serialize)]
#[serde(tag = "status", rename_all = "snake_case")]
/// Output artifact status written into an edit report.
pub enum BagStatus {
    /// Capture was not requested.
    Disabled,
    /// The output is still being written.
    Running,
    /// Capture finished successfully.
    Finalized {
        /// Number of complete messages written.
        messages: u64,
    },
    /// Capture or finalization failed.
    Failed {
        /// Number of complete messages written.
        messages: u64,
        /// Whether the MCAP footer was written.
        finalized: bool,
        /// First error returned by the writer.
        reason: String,
    },
}

struct Channel {
    id: u16,
    schema_hash: u64,
    next: u64,
}

/// An edit output writer with deterministic channel ordering and wire stamps.
pub struct OutBag {
    writer: BagWriter,
    channels: BTreeMap<String, Channel>,
    messages: u64,
    error: Option<String>,
}

impl OutBag {
    /// Create a new output without overwriting an existing file.
    pub fn open(path: &Path) -> Result<Self, String> {
        let file = OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(path)
            .map_err(|e| format!("cannot create output bag {}: {e}", path.display()))?;
        let sink = FileSink::from_file(file).map_err(|e| e.to_string())?;
        let config = BagWriterConfig {
            library: "rmw_cerulion edit replay".into(),
            ..BagWriterConfig::default()
        };
        let writer = BagWriter::with_sink(sink, config, &[]).map_err(|e| e.to_string())?;
        Ok(Self {
            writer,
            channels: BTreeMap::new(),
            messages: 0,
            error: None,
        })
    }

    /// Capture a full wire frame at the supplied virtual timestamp.
    pub fn append(&mut self, schema: &TopicSchema, mut frame: Vec<u8>, stamp: u64) {
        if self.error.is_none() {
            if let Err(reason) = self.write(schema, &mut frame, stamp, false) {
                self.fail(reason);
            }
        }
    }

    /// Record the same normalized frame the graph delivered to subscribers.
    /// A resumed writer can start its suffix at a nonzero sequence.
    pub fn append_granted(
        &mut self,
        schema: &TopicSchema,
        mut frame: Vec<u8>,
        stamp: u64,
    ) -> Result<(), String> {
        self.write(schema, &mut frame, stamp, true)
    }

    fn write(
        &mut self,
        schema: &TopicSchema,
        frame: &mut [u8],
        stamp: u64,
        granted: bool,
    ) -> Result<(), String> {
        let mut header = WireHeader::read_from_buf(frame)
            .filter(|h| {
                h.schema_hash == schema.schema_hash
                    && h.total_size as usize <= frame.len()
                    && h.total_size as usize >= WireHeader::SIZE + schema.wire_fixed_size as usize
            })
            .ok_or_else(|| format!("output on {} has an invalid wire frame", schema.topic))?;
        let channel = match self.channels.entry(schema.topic.clone()) {
            std::collections::btree_map::Entry::Vacant(e) => {
                let id = self
                    .writer
                    .register_topic(schema)
                    .map_err(|e| e.to_string())?;
                e.insert(Channel {
                    id,
                    schema_hash: schema.schema_hash,
                    next: 0,
                })
            }
            std::collections::btree_map::Entry::Occupied(e) => e.into_mut(),
        };
        if channel.schema_hash != schema.schema_hash {
            return Err(format!(
                "output on {} uses more than one schema",
                schema.topic
            ));
        }
        let sequence = if granted {
            if header.total_size as usize != frame.len()
                || header.timestamp_ns != stamp
                || (channel.next != 0 && channel.next != u64::from(header.sequence))
            {
                return Err(format!(
                    "non-contiguous or mistimed granted output on {}",
                    schema.topic
                ));
            }
            header.sequence
        } else {
            u32::try_from(channel.next)
                .map_err(|_| format!("output sequence overflow on {}", schema.topic))?
        };
        if !granted {
            header.sequence = sequence;
            header.timestamp_ns = stamp;
            header.step_tag = StepTag::UNTAGGED;
            header.write_to_buf(frame);
        }
        self.writer
            .write_message(
                channel.id,
                sequence,
                stamp,
                stamp,
                &[&frame[..header.total_size as usize]],
            )
            .map_err(|e| e.to_string())?;
        channel.next = u64::from(sequence) + 1;
        self.messages += 1;
        Ok(())
    }

    /// Latch the first failure and stop accepting new frames.
    pub fn fail(&mut self, reason: String) {
        if self.error.is_none() {
            tracing::error!(error = %reason, "could not capture edit replay output");
            self.error = Some(reason);
        }
    }

    /// Close the MCAP writer and report both capture and finalization failures.
    pub fn finalize(self) -> BagStatus {
        let result = self.writer.finalize();
        let finalized = result.is_ok();
        let reason = self.error.or_else(|| result.err().map(|e| e.to_string()));
        if let Some(reason) = reason {
            BagStatus::Failed {
                messages: self.messages,
                finalized,
                reason,
            }
        } else {
            BagStatus::Finalized {
                messages: self.messages,
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_granted_suffix_retains_the_consumed_frame_and_nonzero_writer_sequence() {
        let path =
            std::env::temp_dir().join(format!("cer-edit-suffix-{}.mcap", std::process::id()));
        let schema = TopicSchema {
            topic: "/plan".into(),
            schema_name: "std_msgs/Int32".into(),
            schema_hash: 19,
            wire_fixed_size: 4,
        };
        let mut writer = OutBag::open(&path).unwrap();
        let mut expected = Vec::new();
        for (sequence, value, time) in [(17, 38i32, 42), (18, 72, 43)] {
            let mut frame = vec![0; WireHeader::SIZE + 4];
            let mut header = WireHeader::new(19, sequence, time);
            header.total_size = frame.len() as u32;
            header.write_to_buf(&mut frame);
            frame[WireHeader::SIZE..].copy_from_slice(&value.to_le_bytes());
            writer.append_granted(&schema, frame.clone(), time).unwrap();
            expected.push(frame);
        }
        assert!(matches!(
            writer.finalize(),
            BagStatus::Finalized { messages: 2 }
        ));
        let bytes = std::fs::read(&path).unwrap();
        std::fs::remove_file(&path).unwrap();
        let messages = mcap::MessageStream::new(&bytes)
            .unwrap()
            .collect::<Result<Vec<_>, _>>()
            .unwrap();
        assert_eq!(
            messages
                .iter()
                .map(|m| (m.sequence, m.publish_time))
                .collect::<Vec<_>>(),
            [(17, 42), (18, 43)]
        );
        assert_eq!(
            messages.iter().map(|m| m.data.as_ref()).collect::<Vec<_>>(),
            expected
        );
    }
}
