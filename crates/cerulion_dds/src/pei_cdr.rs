// SPDX-License-Identifier: AGPL-3.0-only
//! Dual-width CDR decoder for ros_discovery_info
//! (rmw_dds_common/msg/ParticipantEntitiesInfo).
//!
//! ROS 2 changed rmw_dds_common/msg/Gid from char[24] (Galactic/Humble)
//! to char[16] (Iron/Jazzy/Kilted/Lyrical). Both widths share the same DDS
//! topic (ros_discovery_info), type name
//! (rmw_dds_common::msg::dds_::ParticipantEntitiesInfo_), and field layout:
//!
//! - ParticipantEntitiesInfo:
//!   - Gid gid (char[W], W in {16, 24})
//!   - NodeEntitiesInfo[] node_entities_info_seq
//! - NodeEntitiesInfo:
//!   - string<=256 node_namespace (u32 len incl. NUL + bytes + NUL)
//!   - string<=256 node_name (u32 len incl. NUL + bytes + NUL)
//!   - Gid[] reader_gid_seq (u32 count + count * W bytes)
//!   - Gid[] writer_gid_seq (u32 count + count * W bytes)
//!
//! Because Gid is a fixed-size byte array with no length prefix on the wire,
//! this decoder attempts both widths against the raw CDR payload and accepts
//! the width that validly consumes the whole payload. If both widths parse and
//! disagree on the decoded participant/node table, the sample is rejected as
//! ambiguous.

use std::fmt;

/// Maximum string byte length declared in NodeEntitiesInfo.msg
/// (string<=256), excluding the CDR trailing NUL terminator.
const MAX_NODE_STRING_BYTES: usize = 256;

/// Maximum trailing RTPS/CDR 4-byte alignment padding bytes accepted after a
/// complete ParticipantEntitiesInfo payload.
const MAX_TRAILING_PAD_BYTES: usize = 3;

/// Wire endianness of a CDR payload (from RTPS RepresentationIdentifier).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CdrEndian {
    Little,
    Big,
}

/// Decoded GID width of a ParticipantEntitiesInfo sample.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GidWidth {
    /// Iron and newer (16-byte Gid).
    Bytes16,
    /// Pre-Iron: Galactic/Humble (24-byte Gid; first 16 bytes are the DDS GUID).
    Bytes24,
}

impl GidWidth {
    const fn byte_len(self) -> usize {
        match self {
            Self::Bytes16 => 16,
            Self::Bytes24 => 24,
        }
    }
}

/// One decoded ROS 2 node from NodeEntitiesInfo.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DecodedNodeInfo {
    pub namespace: String,
    pub name: String,
}

/// One decoded ParticipantEntitiesInfo sample, independent of wire GID width.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DecodedPei {
    /// The participant's 12-byte RTPS GUID prefix (gid[0..12]).
    pub participant_prefix: [u8; 12],
    /// The ROS 2 nodes hosted by this participant.
    pub nodes: Vec<DecodedNodeInfo>,
    /// The GID width that decoded this sample.
    pub gid_width: GidWidth,
}

/// Reason a single-width parse failed.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum WidthParseError {
    Truncated,
    InvalidStringLength(u32),
    MissingNulTerminator,
    InteriorNul,
    InvalidUtf8,
    EmptyNodeName,
    CountOverflow,
    TrailingBytes(usize),
}

impl fmt::Display for WidthParseError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Truncated => f.write_str("truncated payload"),
            Self::InvalidStringLength(n) => write!(f, "invalid string length {n}"),
            Self::MissingNulTerminator => f.write_str("string missing NUL terminator"),
            Self::InteriorNul => f.write_str("string contains interior NUL"),
            Self::InvalidUtf8 => f.write_str("string is not valid UTF-8"),
            Self::EmptyNodeName => f.write_str("empty node_name"),
            Self::CountOverflow => f.write_str("sequence length overflow"),
            Self::TrailingBytes(n) => write!(f, "{n} unexpected trailing byte(s)"),
        }
    }
}

/// Error returned when a raw ros_discovery_info CDR payload cannot be decoded
/// unambiguously under either 16-byte or 24-byte GID encoding.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PeiDecodeError {
    /// Both 16-byte and 24-byte parsers consumed the payload validly and
    /// produced different participant prefixes or node tables.
    Ambiguous,
    /// Neither 16-byte nor 24-byte parsing succeeded.
    Invalid {
        err_16: WidthParseError,
        err_24: WidthParseError,
    },
    /// Unsupported RTPS representation identifier.
    UnsupportedEncoding(String),
}

impl fmt::Display for PeiDecodeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Ambiguous => f.write_str(
                "ambiguous ros_discovery_info payload: both 16-byte and 24-byte GID parses succeeded with different results",
            ),
            Self::Invalid { err_16, err_24 } => write!(
                f,
                "invalid ros_discovery_info payload (16-byte: {err_16}; 24-byte: {err_24})"
            ),
            Self::UnsupportedEncoding(enc) => {
                write!(f, "unsupported ros_discovery_info CDR encoding: {enc}")
            }
        }
    }
}

impl std::error::Error for PeiDecodeError {}

/// Decode a raw CDR-encoded ParticipantEntitiesInfo payload (after the 4-byte
/// RTPS encapsulation header has been stripped), accepting either 16-byte
/// (Iron/Jazzy+) or 24-byte (Humble/Galactic) GIDs.
pub fn decode_pei_cdr(input: &[u8], endian: CdrEndian) -> Result<DecodedPei, PeiDecodeError> {
    let parse_16 = parse_with_width(input, endian, GidWidth::Bytes16);
    let parse_24 = parse_with_width(input, endian, GidWidth::Bytes24);
    match (parse_16, parse_24) {
        (Ok(p16), Err(_)) => Ok(p16),
        (Err(_), Ok(p24)) => Ok(p24),
        (Ok(p16), Ok(p24)) => {
            if p16.participant_prefix == p24.participant_prefix && p16.nodes == p24.nodes {
                Ok(p16)
            } else {
                Err(PeiDecodeError::Ambiguous)
            }
        }
        (Err(err_16), Err(err_24)) => Err(PeiDecodeError::Invalid { err_16, err_24 }),
    }
}

fn parse_with_width(
    input: &[u8],
    endian: CdrEndian,
    width: GidWidth,
) -> Result<DecodedPei, WidthParseError> {
    let w = width.byte_len();
    let mut cur = CdrCursor::new(input, endian);

    let gid_bytes = cur.take_bytes(w)?;
    let participant_prefix: [u8; 12] = gid_bytes[..12]
        .try_into()
        .expect("GID width is always >= 12");

    let node_count = cur.read_u32()? as usize;
    // Each NodeEntitiesInfo requires at least 4 u32 headers (16 bytes); cap
    // pre-allocation to avoid OOM on crafted counts.
    let max_possible_nodes = cur.remaining() / 16;
    if node_count > max_possible_nodes {
        return Err(WidthParseError::Truncated);
    }

    let mut nodes = Vec::with_capacity(node_count);
    for _ in 0..node_count {
        let namespace = cur.read_string()?;
        let name = cur.read_string()?;
        if name.is_empty() {
            return Err(WidthParseError::EmptyNodeName);
        }

        let reader_count = cur.read_u32()? as usize;
        let reader_bytes = reader_count
            .checked_mul(w)
            .ok_or(WidthParseError::CountOverflow)?;
        cur.skip_bytes(reader_bytes)?;

        let writer_count = cur.read_u32()? as usize;
        let writer_bytes = writer_count
            .checked_mul(w)
            .ok_or(WidthParseError::CountOverflow)?;
        cur.skip_bytes(writer_bytes)?;

        nodes.push(DecodedNodeInfo { namespace, name });
    }

    let trailing = cur.remaining();
    if trailing > MAX_TRAILING_PAD_BYTES {
        return Err(WidthParseError::TrailingBytes(trailing));
    }

    Ok(DecodedPei {
        participant_prefix,
        nodes,
        gid_width: width,
    })
}

struct CdrCursor<'a> {
    buf: &'a [u8],
    pos: usize,
    endian: CdrEndian,
}

impl<'a> CdrCursor<'a> {
    fn new(buf: &'a [u8], endian: CdrEndian) -> Self {
        Self {
            buf,
            pos: 0,
            endian,
        }
    }

    fn remaining(&self) -> usize {
        self.buf.len().saturating_sub(self.pos)
    }

    fn align4(&mut self) -> Result<(), WidthParseError> {
        let aligned = (self.pos + 3) & !3;
        if aligned > self.buf.len() {
            return Err(WidthParseError::Truncated);
        }
        self.pos = aligned;
        Ok(())
    }

    fn take_bytes(&mut self, n: usize) -> Result<&'a [u8], WidthParseError> {
        let end = self
            .pos
            .checked_add(n)
            .ok_or(WidthParseError::CountOverflow)?;
        if end > self.buf.len() {
            return Err(WidthParseError::Truncated);
        }
        let slice = &self.buf[self.pos..end];
        self.pos = end;
        Ok(slice)
    }

    fn skip_bytes(&mut self, n: usize) -> Result<(), WidthParseError> {
        self.take_bytes(n).map(|_| ())
    }

    fn read_u32(&mut self) -> Result<u32, WidthParseError> {
        self.align4()?;
        let bytes: [u8; 4] = self
            .take_bytes(4)?
            .try_into()
            .expect("take_bytes(4) yields 4 bytes");
        Ok(match self.endian {
            CdrEndian::Little => u32::from_le_bytes(bytes),
            CdrEndian::Big => u32::from_be_bytes(bytes),
        })
    }

    fn read_string(&mut self) -> Result<String, WidthParseError> {
        let raw_len = self.read_u32()?;
        let len = raw_len as usize;
        // CDR strings include a trailing NUL byte, so valid lengths are 1..=257.
        if len == 0 || len > MAX_NODE_STRING_BYTES + 1 {
            return Err(WidthParseError::InvalidStringLength(raw_len));
        }
        let bytes = self.take_bytes(len)?;
        if *bytes.last().expect("len >= 1") != 0 {
            return Err(WidthParseError::MissingNulTerminator);
        }
        let body = &bytes[..len - 1];
        if body.contains(&0) {
            return Err(WidthParseError::InteriorNul);
        }
        let s = std::str::from_utf8(body).map_err(|_| WidthParseError::InvalidUtf8)?;
        Ok(s.to_owned())
    }
}

#[cfg(feature = "live")]
pub(crate) mod adapter {
    use ros2_client::rustdds::no_key::{Decode, DefaultDecoder, DeserializerAdapter};
    use ros2_client::rustdds::RepresentationIdentifier;

    use super::{decode_pei_cdr, CdrEndian, DecodedPei, PeiDecodeError};

    const SUPPORTED_ENCODINGS: [RepresentationIdentifier; 2] = [
        RepresentationIdentifier::CDR_LE,
        RepresentationIdentifier::CDR_BE,
    ];

    /// rustdds deserializer adapter for ros_discovery_info that decodes
    /// both 16-byte (Iron+) and 24-byte (Humble/Galactic) GIDs at runtime.
    pub(crate) struct PeiCdrAdapter;

    /// Stateless default decoder for PeiCdrAdapter.
    #[derive(Clone, Copy)]
    pub(crate) struct PeiCdrDecoder;

    impl DeserializerAdapter<DecodedPei> for PeiCdrAdapter {
        type Error = PeiDecodeError;
        type Decoded = DecodedPei;

        fn supported_encodings() -> &'static [RepresentationIdentifier] {
            &SUPPORTED_ENCODINGS
        }

        fn transform_decoded(decoded: Self::Decoded) -> DecodedPei {
            decoded
        }
    }

    impl DefaultDecoder<DecodedPei> for PeiCdrAdapter {
        type Decoder = PeiCdrDecoder;
        const DECODER: Self::Decoder = PeiCdrDecoder;
    }

    impl<'de> Decode<'de, DecodedPei> for PeiCdrDecoder {
        type Error = PeiDecodeError;

        fn decode_bytes(
            self,
            input_bytes: &'de [u8],
            encoding: RepresentationIdentifier,
        ) -> Result<DecodedPei, Self::Error> {
            let endian = match encoding {
                RepresentationIdentifier::CDR_LE | RepresentationIdentifier::PL_CDR_LE => {
                    CdrEndian::Little
                }
                RepresentationIdentifier::CDR_BE | RepresentationIdentifier::PL_CDR_BE => {
                    CdrEndian::Big
                }
                other => {
                    return Err(PeiDecodeError::UnsupportedEncoding(format!("{other:?}")));
                }
            };
            decode_pei_cdr(input_bytes, endian)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Hand-built CDR little-endian ParticipantEntitiesInfo with 16-byte
    /// (Jazzy/Iron+) GIDs:
    /// - participant GID: 0x01..=0x10 (prefix = 0x01..=0x0c)
    /// - 1 node: namespace = "/", name = "talker", 1 reader GID, 1 writer GID
    #[test]
    fn decodes_hand_written_16_byte_jazzy_fixture_le() {
        #[rustfmt::skip]
        let bytes: Vec<u8> = vec![
            // Participant Gid (16 bytes)
            0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08,
            0x09, 0x0a, 0x0b, 0x0c, 0x00, 0x00, 0x01, 0xc1,
            // node_entities_info_seq len = 1
            0x01, 0x00, 0x00, 0x00,
            // node_namespace: len = 2 ("/\0"), padded to 4
            0x02, 0x00, 0x00, 0x00, b'/', 0x00, 0x00, 0x00,
            // node_name: len = 7 ("talker\0"), padded to 8
            0x07, 0x00, 0x00, 0x00, b't', b'a', b'l', b'k', b'e', b'r', 0x00, 0x00,
            // reader_gid_seq len = 1 + 16-byte GID
            0x01, 0x00, 0x00, 0x00,
            0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08,
            0x09, 0x0a, 0x0b, 0x0c, 0x00, 0x00, 0x02, 0x04,
            // writer_gid_seq len = 1 + 16-byte GID
            0x01, 0x00, 0x00, 0x00,
            0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08,
            0x09, 0x0a, 0x0b, 0x0c, 0x00, 0x00, 0x03, 0x03,
        ];

        let decoded = decode_pei_cdr(&bytes, CdrEndian::Little).expect("16-byte Jazzy PEI");
        assert_eq!(decoded.gid_width, GidWidth::Bytes16);
        assert_eq!(
            decoded.participant_prefix,
            [0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0a, 0x0b, 0x0c]
        );
        assert_eq!(
            decoded.nodes,
            vec![DecodedNodeInfo {
                namespace: "/".to_string(),
                name: "talker".to_string(),
            }]
        );
    }

    /// Hand-built CDR little-endian ParticipantEntitiesInfo with 24-byte
    /// (Humble/Galactic) GIDs (16-byte DDS GUID + 8 zero padding bytes):
    /// - participant GID: 0x10..=0x1f + 8 zeros (prefix = 0x10..=0x1b)
    /// - 2 nodes: ("/", "talker") with 0 readers / 1 writer, and
    ///   ("/robot", "listener") with 1 reader / 0 writers
    #[test]
    fn decodes_hand_written_24_byte_humble_fixture_le() {
        #[rustfmt::skip]
        let bytes: Vec<u8> = vec![
            // Participant Gid (24 bytes: 16-byte GUID + 8 zero bytes)
            0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17,
            0x18, 0x19, 0x1a, 0x1b, 0x00, 0x00, 0x01, 0xc1,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            // node_entities_info_seq len = 2
            0x02, 0x00, 0x00, 0x00,
            // Node 0: namespace = "/", name = "talker"
            0x02, 0x00, 0x00, 0x00, b'/', 0x00, 0x00, 0x00,
            0x07, 0x00, 0x00, 0x00, b't', b'a', b'l', b'k', b'e', b'r', 0x00, 0x00,
            // reader_gid_seq len = 0
            0x00, 0x00, 0x00, 0x00,
            // writer_gid_seq len = 1 + 24-byte GID
            0x01, 0x00, 0x00, 0x00,
            0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17,
            0x18, 0x19, 0x1a, 0x1b, 0x00, 0x00, 0x03, 0x03,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            // Node 1: namespace = "/robot", name = "listener"
            0x07, 0x00, 0x00, 0x00, b'/', b'r', b'o', b'b', b'o', b't', 0x00, 0x00,
            0x09, 0x00, 0x00, 0x00, b'l', b'i', b's', b't', b'e', b'n', b'e', b'r', 0x00, 0x00, 0x00, 0x00,
            // reader_gid_seq len = 1 + 24-byte GID
            0x01, 0x00, 0x00, 0x00,
            0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17,
            0x18, 0x19, 0x1a, 0x1b, 0x00, 0x00, 0x04, 0x04,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            // writer_gid_seq len = 0
            0x00, 0x00, 0x00, 0x00,
        ];

        let decoded = decode_pei_cdr(&bytes, CdrEndian::Little).expect("24-byte Humble PEI");
        assert_eq!(decoded.gid_width, GidWidth::Bytes24);
        assert_eq!(
            decoded.participant_prefix,
            [0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x1b]
        );
        assert_eq!(
            decoded.nodes,
            vec![
                DecodedNodeInfo {
                    namespace: "/".to_string(),
                    name: "talker".to_string(),
                },
                DecodedNodeInfo {
                    namespace: "/robot".to_string(),
                    name: "listener".to_string(),
                },
            ]
        );
    }

    /// Big-endian 24-byte PEI with 0 nodes (e.g. participant shutting down)
    /// and 2 trailing alignment bytes.
    #[test]
    fn decodes_big_endian_24_byte_empty_node_list_with_trailing_pad() {
        #[rustfmt::skip]
        let bytes: Vec<u8> = vec![
            0xaa, 0xbb, 0xcc, 0xdd, 0x01, 0x02, 0x03, 0x04,
            0x05, 0x06, 0x07, 0x08, 0x00, 0x00, 0x01, 0xc1,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            // node_entities_info_seq len = 0 (big endian)
            0x00, 0x00, 0x00, 0x00,
            // 2 trailing pad bytes (<= 3 allowed)
            0x00, 0x00,
        ];

        let decoded = decode_pei_cdr(&bytes, CdrEndian::Big).expect("BE 24-byte PEI");
        assert_eq!(decoded.gid_width, GidWidth::Bytes24);
        assert_eq!(
            decoded.participant_prefix,
            [0xaa, 0xbb, 0xcc, 0xdd, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08]
        );
        assert!(decoded.nodes.is_empty());
    }

    /// Big-endian 16-byte PEI with 1 node.
    #[test]
    fn decodes_big_endian_16_byte_fixture() {
        #[rustfmt::skip]
        let bytes: Vec<u8> = vec![
            0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x28,
            0x29, 0x2a, 0x2b, 0x2c, 0x00, 0x00, 0x01, 0xc1,
            // node_entities_info_seq len = 1 (BE)
            0x00, 0x00, 0x00, 0x01,
            // ns = "/\0" (BE len = 2)
            0x00, 0x00, 0x00, 0x02, b'/', 0x00, 0x00, 0x00,
            // name = "n\0" (BE len = 2)
            0x00, 0x00, 0x00, 0x02, b'n', 0x00, 0x00, 0x00,
            // 0 readers, 0 writers
            0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00,
        ];

        let decoded = decode_pei_cdr(&bytes, CdrEndian::Big).expect("BE 16-byte PEI");
        assert_eq!(decoded.gid_width, GidWidth::Bytes16);
        assert_eq!(
            decoded.nodes,
            vec![DecodedNodeInfo {
                namespace: "/".to_string(),
                name: "n".to_string(),
            }]
        );
    }

    /// Truncated payloads fail under both widths.
    #[test]
    fn rejects_truncated_payloads() {
        // Shorter than 16 bytes
        let err = decode_pei_cdr(&[0x01; 12], CdrEndian::Little).unwrap_err();
        assert!(matches!(
            err,
            PeiDecodeError::Invalid {
                err_16: WidthParseError::Truncated,
                err_24: WidthParseError::Truncated,
            }
        ));

        // 16-byte GID + node_count = 1, then truncated before string
        let mid_node: Vec<u8> = [0x01u8; 16]
            .into_iter()
            .chain([0x01, 0x00, 0x00, 0x00, 0x05, 0x00])
            .collect();
        let err = decode_pei_cdr(&mid_node, CdrEndian::Little).unwrap_err();
        assert!(matches!(err, PeiDecodeError::Invalid { .. }));
    }

    /// A hand-crafted 76-byte payload that validly parses under BOTH 16-byte
    /// (ns="\x01", name="a", 2 readers, 0 writers) and 24-byte (ns="a",
    /// name="b", 1 reader, 0 writers) with different node tables MUST be
    /// rejected as Ambiguous rather than guessed.
    #[test]
    fn rejects_ambiguous_payload_when_both_widths_parse_and_disagree() {
        #[rustfmt::skip]
        let bytes: Vec<u8> = vec![
            // [0..16]: shared 16-byte prefix + entity id
            0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08,
            0x09, 0x0a, 0x0b, 0x0c, 0x00, 0x00, 0x01, 0xc1,
            // [16..24]: 16-byte sees node_count=1, ns_len=2; 24-byte treats as gid[16..24]
            0x01, 0x00, 0x00, 0x00,
            0x02, 0x00, 0x00, 0x00,
            // [24..28]: 16-byte sees ns="\x01\0" + 2 pad; 24-byte sees node_count=1
            0x01, 0x00, 0x00, 0x00,
            // [28..36]: 16-byte sees name="a"; 24-byte sees ns="a"
            0x02, 0x00, 0x00, 0x00, b'a', 0x00, 0x00, 0x00,
            // [36..40]: 16-byte sees reader_count=2 (32 bytes); 24-byte sees name_len=2
            0x02, 0x00, 0x00, 0x00,
            // [40..44]: 16-byte treats as reader_gid[0][0..4]; 24-byte sees name="b\0" + 2 pad
            b'b', 0x00, 0x00, 0x00,
            // [44..48]: 16-byte treats as reader_gid[0][4..8]; 24-byte sees reader_count=1 (24 bytes)
            0x01, 0x00, 0x00, 0x00,
            // [48..72]: 24 bytes (rest of 16-byte's 2 reader GIDs; all of 24-byte's 1 reader GID)
            0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55,
            0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55,
            0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55,
            // [72..76]: both see writer_count=0
            0x00, 0x00, 0x00, 0x00,
        ];

        assert_eq!(bytes.len(), 76);
        // Confirm both individual parsers genuinely succeed with different nodes.
        let p16 = parse_with_width(&bytes, CdrEndian::Little, GidWidth::Bytes16)
            .expect("16-byte parse succeeds");
        let p24 = parse_with_width(&bytes, CdrEndian::Little, GidWidth::Bytes24)
            .expect("24-byte parse succeeds");
        assert_ne!(p16.nodes, p24.nodes);

        // And the dual-width entry point rejects it as Ambiguous.
        let err = decode_pei_cdr(&bytes, CdrEndian::Little).unwrap_err();
        assert_eq!(err, PeiDecodeError::Ambiguous);
    }

    /// Trailing bytes beyond 3 bytes (e.g. 4 extra bytes) are rejected.
    #[test]
    fn rejects_excess_trailing_bytes() {
        let mut bytes = vec![0x01u8; 16];
        bytes.extend_from_slice(&[0x00, 0x00, 0x00, 0x00]); // node_count = 0
        bytes.extend_from_slice(&[0x00, 0x00, 0x00, 0x00]); // 4 trailing bytes
        let err = decode_pei_cdr(&bytes, CdrEndian::Little).unwrap_err();
        assert_eq!(
            err,
            PeiDecodeError::Invalid {
                err_16: WidthParseError::TrailingBytes(4),
                err_24: WidthParseError::Truncated,
            }
        );
    }

    /// Missing NUL terminator and empty node_name are rejected.
    #[test]
    fn rejects_malformed_strings() {
        #[rustfmt::skip]
        let no_nul: Vec<u8> = vec![
            0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08,
            0x09, 0x0a, 0x0b, 0x0c, 0x00, 0x00, 0x01, 0xc1,
            0x01, 0x00, 0x00, 0x00,
            0x02, 0x00, 0x00, 0x00, b'/', b'x', 0x00, 0x00, // missing NUL at index 1
            0x02, 0x00, 0x00, 0x00, b'a', 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00,
        ];
        assert!(matches!(
            decode_pei_cdr(&no_nul, CdrEndian::Little),
            Err(PeiDecodeError::Invalid {
                err_16: WidthParseError::MissingNulTerminator,
                ..
            })
        ));

        #[rustfmt::skip]
        let empty_name: Vec<u8> = vec![
            0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08,
            0x09, 0x0a, 0x0b, 0x0c, 0x00, 0x00, 0x01, 0xc1,
            0x01, 0x00, 0x00, 0x00,
            0x02, 0x00, 0x00, 0x00, b'/', 0x00, 0x00, 0x00,
            0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // empty node_name
            0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00,
        ];
        assert!(matches!(
            decode_pei_cdr(&empty_name, CdrEndian::Little),
            Err(PeiDecodeError::Invalid {
                err_16: WidthParseError::EmptyNodeName,
                ..
            })
        ));
    }

    #[cfg(feature = "live")]
    #[test]
    fn adapter_rejects_pl_cdr_encodings() {
        use ros2_client::rustdds::no_key::{Decode, DeserializerAdapter};
        use ros2_client::rustdds::RepresentationIdentifier;

        let supported = adapter::PeiCdrAdapter::supported_encodings();
        assert_eq!(
            supported,
            &[
                RepresentationIdentifier::CDR_LE,
                RepresentationIdentifier::CDR_BE,
            ]
        );
        for enc in [
            RepresentationIdentifier::PL_CDR_LE,
            RepresentationIdentifier::PL_CDR_BE,
        ] {
            let err = adapter::PeiCdrDecoder
                .decode_bytes(&[], enc)
                .expect_err("PL_CDR must be rejected");
            assert_eq!(err, PeiDecodeError::UnsupportedEncoding(enc.as_bytes()));
        }
    }
}
