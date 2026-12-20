use std::collections::BTreeMap;
use std::path::Path;

use cerulion_bag::{BagChannel, BagCompleteness, BagReader, FrameSpan};
use cerulion_core::wire::{OffsetEntry, WireHeader, WIRE_HEADER_VERSION};
use serde::Serialize;

use super::super::log::{TakeKind, TakeRec};
use super::timeline::{Event, Pos, Timeline};
use crate::bridge::AnyBridge;
use crate::ffi::RMW_RET_OK;

#[derive(Clone, Copy, Debug, Serialize)]
#[serde(rename_all = "snake_case")]
pub(super) enum Alignment {
    Anchored,
    SourceStamp,
}

#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize)]
#[serde(tag = "cause", rename_all = "snake_case")]
pub(super) enum FeedRefusal {
    Unreadable { detail: String },
    Unfinalized,
    LegacyHeader,
    AmbiguousAnchors,
    NoOverlap,
    SchemaMismatch,
    Layout,
}

impl std::fmt::Display for FeedRefusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::Unreadable { detail } => {
                return write!(f, "the companion bag is unreadable: {detail}")
            }
            Self::Unfinalized => "the companion bag is not finalized",
            Self::LegacyHeader => "the companion bag uses an older wire header",
            Self::AmbiguousAnchors => {
                "the companion bag has ambiguous or insufficient shared clock anchors"
            }
            Self::NoOverlap => {
                "the companion bag and delivery log have no usable source stamp overlap"
            }
            Self::SchemaMismatch => "the companion channel schema does not match this subscription",
            Self::Layout => "a companion frame falls outside the subscription's wire layout",
        })
    }
}

#[derive(Clone, Copy)]
pub(super) struct FeedFrame {
    pub pos: Pos,
    span: FrameSpan,
    stamp: u64,
    sequence: u32,
    channel: u16,
    latched_only: bool,
}

pub(super) struct BagFeed {
    reader: BagReader,
    pub alignment: Alignment,
    channels: BTreeMap<u16, BagChannel>,
    topics: BTreeMap<String, Vec<FeedFrame>>,
    malformed: BTreeMap<String, FeedRefusal>,
}

pub(super) struct Selection {
    pub frames: Vec<FeedFrame>,
    pub latched: bool,
}

type Anchors = Vec<(u64, u64)>;
type ClockKey<'a> = (i64, u64, &'a [u8]);

fn unreadable(error: impl std::fmt::Display) -> FeedRefusal {
    FeedRefusal::Unreadable {
        detail: error.to_string(),
    }
}

fn frame_parts(frame: &[u8]) -> Option<(WireHeader, &[u8])> {
    let header = WireHeader::read_from_buf(frame)?;
    Some((
        header,
        frame.get(WireHeader::SIZE..header.total_size as usize)?,
    ))
}

#[derive(Clone, Copy)]
pub(super) struct FrameLayout {
    schema_hash: u64,
    fixed: usize,
    variable: usize,
    writable: bool,
}

impl FrameLayout {
    pub(super) fn of(bridge: &AnyBridge) -> Self {
        Self {
            schema_hash: bridge.schema_hash(),
            fixed: bridge.layout().fixed_size,
            variable: bridge.layout().variable_fields.len(),
            writable: bridge.unwritable_bool_seq().is_none(),
        }
    }

    pub(super) fn body(self, frame: &[u8]) -> Result<&[u8], FeedRefusal> {
        let (header, body) = frame_parts(frame).ok_or(FeedRefusal::Layout)?;
        if header.schema_hash != self.schema_hash {
            return Err(FeedRefusal::SchemaMismatch);
        }
        let floor = self
            .variable
            .checked_mul(OffsetEntry::SIZE)
            .and_then(|table| self.fixed.checked_add(table))
            .ok_or(FeedRefusal::Layout)?;
        if !self.writable
            || header.offset_table_count as usize != self.variable
            || (self.variable != 0 && header.offset_table_offset as usize != self.fixed)
            || body.len() < floor
            || (self.variable == 0 && body.len() != floor)
        {
            return Err(FeedRefusal::Layout);
        }
        for raw in body[self.fixed..floor]
            .as_chunks::<{ OffsetEntry::SIZE }>()
            .0
        {
            let offset = u32::from_le_bytes(raw[..4].try_into().expect("offset")) as usize;
            let size = u32::from_le_bytes(raw[4..].try_into().expect("size")) as usize;
            if (size != 0 || offset != 0)
                && (offset < floor || offset.checked_add(size).is_none_or(|end| end > body.len()))
            {
                return Err(FeedRefusal::Layout);
            }
        }
        Ok(body)
    }
}

fn source_anchors(timeline: &Timeline) -> Result<Anchors, FeedRefusal> {
    let source: Vec<_> = timeline
        .events
        .values()
        .filter_map(|event| {
            let Event::Input(take) = event else {
                return None;
            };
            (take.kind == TakeKind::Message)
                .then(|| {
                    u64::try_from(take.source_ts)
                        .ok()
                        .map(|stamp| (stamp, take.k))
                })
                .flatten()
        })
        .collect();
    if source.windows(2).any(|pair| pair[0].0 > pair[1].0)
        || !source
            .first()
            .zip(source.last())
            .is_some_and(|(a, b)| a.0 < b.0)
    {
        return Err(FeedRefusal::NoOverlap);
    }
    Ok(source)
}

fn choose_alignment(
    timeline: &Timeline,
    clock: &BTreeMap<ClockKey<'_>, usize>,
) -> Result<(Alignment, Anchors), FeedRefusal> {
    let mut shared = Vec::new();
    let mut seen_per_entity = BTreeMap::<(u32, ClockKey<'_>), ()>::new();
    let mut seen_keys = BTreeMap::<ClockKey<'_>, u64>::new();
    for event in timeline.events.values() {
        let Event::Input(take) = event else {
            continue;
        };
        if !timeline.is_clock(take) {
            continue;
        }
        let Ok(stamp) = u64::try_from(take.source_ts) else {
            continue;
        };
        let key = (take.seq, stamp, take.body.as_slice());
        if let Some(&count) = clock.get(&key) {
            if count != 1 || seen_per_entity.insert((take.entity, key), ()).is_some() {
                return Err(FeedRefusal::AmbiguousAnchors);
            }
            if seen_keys.insert(key, take.k).is_none() {
                shared.push((stamp, take.k));
            }
        }
    }
    if shared.is_empty() {
        return Ok((Alignment::SourceStamp, source_anchors(timeline)?));
    }
    if shared.len() < 2 || shared.windows(2).any(|pair| pair[0].0 >= pair[1].0) {
        return Err(FeedRefusal::AmbiguousAnchors);
    }
    Ok((Alignment::Anchored, shared))
}

impl BagFeed {
    pub(super) fn load(path: &Path, timeline: &Timeline) -> Result<Self, FeedRefusal> {
        let reader = BagReader::open(path).map_err(unreadable)?;
        if !matches!(
            reader.completeness().map_err(unreadable)?,
            BagCompleteness::Finalized
        ) {
            return Err(FeedRefusal::Unfinalized);
        }
        if !reader
            .legacy_wire_header_topics()
            .map_err(unreadable)?
            .is_empty()
        {
            return Err(FeedRefusal::LegacyHeader);
        }
        let channels: BTreeMap<_, _> = reader
            .channels()
            .map_err(unreadable)?
            .into_iter()
            .map(|channel| (channel.id, channel))
            .collect();
        let mut frames = Vec::new();
        let mut clock = BTreeMap::<ClockKey<'_>, usize>::new();
        let mut malformed = BTreeMap::new();
        let mut walk = reader.user_frames_as_recorded().map_err(unreadable)?;
        while let Some((channel, span)) = walk.next_user_frame().map_err(unreadable)? {
            let topic = walk.topic(channel);
            let Some(schema) = channels.get(&channel).and_then(|c| c.descriptor.as_ref()) else {
                malformed.insert(topic.to_string(), FeedRefusal::SchemaMismatch);
                continue;
            };
            if schema.wire_header_version != WIRE_HEADER_VERSION {
                return Err(FeedRefusal::LegacyHeader);
            }
            let Some((header, body)) = frame_parts(reader.frame(&span)) else {
                malformed.insert(topic.to_string(), FeedRefusal::Layout);
                continue;
            };
            if header.schema_hash != schema.schema_hash {
                malformed.insert(topic.to_string(), FeedRefusal::SchemaMismatch);
                continue;
            }
            if topic == "/clock" {
                *clock
                    .entry((header.sequence.into(), header.timestamp_ns, body))
                    .or_default() += 1;
            }
            frames.push(FeedFrame {
                pos: Pos::default(),
                span,
                stamp: header.timestamp_ns,
                sequence: header.sequence,
                channel,
                latched_only: false,
            });
        }
        if let Some(reason) = malformed.get("/clock") {
            return Err(reason.clone());
        }
        let (alignment, anchors) = choose_alignment(timeline, &clock)?;
        let lo = anchors[0].0;
        let hi = anchors.last().expect("alignment has anchors").0;
        if !frames.iter().any(|f| (lo..=hi).contains(&f.stamp)) {
            return Err(FeedRefusal::NoOverlap);
        }
        frames.sort_by_key(|frame| frame.stamp);
        let mut before = BTreeMap::new();
        let mut aligned = Vec::new();
        for frame in frames {
            let channel = &channels[&frame.channel];
            if frame.stamp < lo {
                before.insert(
                    channel.topic.clone(),
                    FeedFrame {
                        latched_only: true,
                        ..frame
                    },
                );
            } else if frame.stamp <= hi {
                aligned.push(frame);
            }
        }
        drop(aligned.splice(..0, before.into_values()));
        let mut topics = BTreeMap::<String, Vec<FeedFrame>>::new();
        let mut previous = Pos::default();
        for frame in aligned {
            let next = anchors.partition_point(|&(stamp, _)| stamp <= frame.stamp);
            let k = anchors[next.saturating_sub(1)].1;
            let sub = if previous.k == k {
                previous.sub.checked_add(1).ok_or(FeedRefusal::Layout)?
            } else {
                1
            };
            previous = Pos { k, sub };
            let topic = &channels[&frame.channel].topic;
            topics.entry(topic.clone()).or_default().push(FeedFrame {
                pos: previous,
                ..frame
            });
        }
        Ok(Self {
            reader,
            alignment,
            channels,
            topics,
            malformed,
        })
    }

    pub(super) fn select(
        &self,
        topic: &str,
        bridge: &AnyBridge,
        transient_local: bool,
    ) -> Result<Option<Selection>, FeedRefusal> {
        if let Some(reason) = self.malformed.get(topic) {
            return Err(reason.clone());
        }
        let mut channels = self
            .channels
            .values()
            .filter(|channel| channel.topic == topic);
        let Some(channel) = channels.next() else {
            return Ok(None);
        };
        if channels.next().is_some() {
            return Err(FeedRefusal::SchemaMismatch);
        }
        let layout = FrameLayout::of(bridge);
        let descriptor = channel
            .descriptor
            .as_ref()
            .ok_or(FeedRefusal::SchemaMismatch)?;
        if descriptor.hash_recipe != cerulion_core::trace::bag::HASH_RECIPE
            || descriptor.schema_hash != bridge.schema_hash()
        {
            return Err(FeedRefusal::SchemaMismatch);
        }
        if bridge.unwritable_bool_seq().is_some() {
            return Err(FeedRefusal::Layout);
        }
        let latched = transient_local && channel.provisioning.latched.unwrap_or(true);
        let frames: Vec<_> = self
            .topics
            .get(topic)
            .into_iter()
            .flatten()
            .copied()
            .filter(|frame| !frame.latched_only || latched)
            .collect();
        if frames.is_empty() {
            return Err(FeedRefusal::NoOverlap);
        }
        for frame in &frames {
            if frame.stamp > i64::MAX as u64 {
                return Err(FeedRefusal::Layout);
            }
            layout.body(self.reader.frame(&frame.span))?;
        }
        Ok(Some(Selection { frames, latched }))
    }

    pub(super) fn take(&self, frame: FeedFrame) -> TakeRec {
        let (_, body) =
            frame_parts(self.reader.frame(&frame.span)).expect("validated companion frame");
        TakeRec {
            k: frame.pos.k,
            thread: 0,
            entity: 0,
            kind: TakeKind::Message,
            ret: RMW_RET_OK,
            taken: true,
            seq: frame.sequence.into(),
            source_ts: frame.stamp as i64,
            received_ts: frame.stamp as i64,
            guid: [0; 16],
            body: body.to_vec(),
        }
    }

    pub(super) fn topic(&self, frame: FeedFrame) -> &str {
        &self.channels[&frame.channel].topic
    }
}

impl FeedFrame {
    pub(super) fn applies(self, latched: bool) -> bool {
        !self.latched_only || latched
    }
}
