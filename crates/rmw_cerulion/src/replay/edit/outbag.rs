use std::collections::BTreeMap;
use std::fs::OpenOptions;
use std::path::Path;

use cerulion_bag::{BagWriter, BagWriterConfig, FileSink, TopicSchema};
use cerulion_core::transport::service::ServiceEnvelope;
use cerulion_core::wire::{StepTag, WireHeader};
use serde::Serialize;

use crate::bridge::AnyBridge;

pub(in crate::replay) enum StagedFrame {
    Publish(Vec<u8>),
    Rpc(RpcFrame),
}

pub(in crate::replay) struct RpcFrame {
    pub schema: TopicSchema,
    pub envelope: ServiceEnvelope,
    pub frame: Vec<u8>,
}

pub(super) fn schema(topic: &str, bridge: &AnyBridge) -> TopicSchema {
    TopicSchema {
        topic: topic.into(),
        schema_name: bridge.qualified_name().into(),
        schema_hash: bridge.schema_hash(),
        wire_fixed_size: bridge.layout().fixed_size as u32,
    }
}

impl RpcFrame {
    pub(in crate::replay) fn stage(
        bridge: &AnyBridge,
        envelope: ServiceEnvelope,
        payload: &[u8],
    ) -> Option<Self> {
        let size = u32::try_from(
            WireHeader::SIZE
                .checked_add(ServiceEnvelope::SIZE)?
                .checked_add(payload.len())?,
        )
        .ok()?;
        let mut header = WireHeader::new(bridge.schema_hash(), 0, 0);
        header.total_size = size;
        let mut frame = vec![0; size as usize];
        header.write_to_buf(&mut frame);
        envelope
            .write_to_buf(&mut frame[WireHeader::SIZE..WireHeader::SIZE + ServiceEnvelope::SIZE]);
        frame[WireHeader::SIZE + ServiceEnvelope::SIZE..].copy_from_slice(payload);
        Some(Self {
            schema: schema("", bridge),
            envelope,
            frame,
        })
    }
}

#[derive(Serialize)]
#[serde(tag = "status", rename_all = "snake_case")]
pub(super) enum BagStatus {
    Disabled,
    Running,
    Finalized {
        messages: u64,
    },
    Failed {
        messages: u64,
        finalized: bool,
        reason: String,
    },
}

struct Channel {
    id: u16,
    schema_hash: u64,
    next: u64,
}

pub(super) struct OutBag {
    writer: BagWriter,
    channels: BTreeMap<String, Channel>,
    messages: u64,
    error: Option<String>,
}

impl OutBag {
    pub(super) fn open(path: &Path) -> Result<Self, String> {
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

    pub(super) fn append(&mut self, schema: &TopicSchema, mut frame: Vec<u8>, stamp: u64) {
        if self.error.is_none() {
            if let Err(reason) = self.write(schema, &mut frame, stamp) {
                self.fail(reason);
            }
        }
    }

    fn write(&mut self, schema: &TopicSchema, frame: &mut [u8], stamp: u64) -> Result<(), String> {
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
        let sequence = u32::try_from(channel.next)
            .map_err(|_| format!("output sequence overflow on {}", schema.topic))?;
        header.sequence = sequence;
        header.timestamp_ns = stamp;
        header.step_tag = StepTag::UNTAGGED;
        header.write_to_buf(frame);
        self.writer
            .write_message(
                channel.id,
                sequence,
                stamp,
                stamp,
                &[&frame[..header.total_size as usize]],
            )
            .map_err(|e| e.to_string())?;
        channel.next += 1;
        self.messages += 1;
        Ok(())
    }

    pub(super) fn fail(&mut self, reason: String) {
        if self.error.is_none() {
            tracing::error!(error = %reason, "could not capture edit replay output");
            self.error = Some(reason);
        }
    }

    pub(super) fn finalize(self) -> BagStatus {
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
