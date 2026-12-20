pub(super) use cerulion_bag::edit_output::{BagStatus, OutBag};
use cerulion_bag::TopicSchema;
use cerulion_core::transport::service::ServiceEnvelope;
use cerulion_core::wire::WireHeader;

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
