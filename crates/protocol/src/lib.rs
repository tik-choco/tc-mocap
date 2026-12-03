//! Versioned binary wire protocol (protobuf) with limit validation.

use prost::Message;

pub mod guards;
pub mod limits;
mod validation;

pub use guards::{RateGuard, SequenceDecision, SequenceGuard, TimeJumpGuard};
pub use validation::*;

/// Generated v1 wire messages. Validate before using received values.
pub mod pb {
    include!(concat!(env!("OUT_DIR"), "/mocap.v1.rs"));
}

/// Only this protocol version is supported by this implementation.
pub const PROTOCOL_VERSION: u32 = 1;

/// Input rejection reasons containing no payload values or remote strings.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum ProtocolError {
    #[error("message exceeds byte limit")]
    TooLarge,
    #[error("malformed protobuf message")]
    Decode,
    #[error("unsupported protocol version")]
    Version,
    #[error("envelope body missing")]
    MissingBody,
    #[error("required field missing: {0}")]
    MissingField(&'static str),
    #[error("string exceeds byte limit: {0}")]
    StringTooLong(&'static str),
    #[error("too many elements: {0}")]
    TooMany(&'static str),
    #[error("non-finite value: {0}")]
    NonFinite(&'static str),
    #[error("value out of range: {0}")]
    OutOfRange(&'static str),
    #[error("unknown enum value: {0}")]
    InvalidEnum(&'static str),
    #[error("unknown joint id")]
    InvalidJoint,
    #[error("duplicate joint id")]
    DuplicateJoint,
    #[error("duplicate board corner id")]
    DuplicateCorner,
    #[error("duplicate or stale sequence")]
    StaleSequence,
    #[error("stale camera epoch")]
    StaleEpoch,
    #[error("stream limit reached")]
    StreamLimit,
    #[error("message rate exceeded")]
    RateLimited,
    #[error("timestamp moved backwards")]
    TimeBackwards,
    #[error("timestamp jumped forwards")]
    TimeJump,
    #[error("invalid guard configuration")]
    GuardConfig,
}

fn validate_header(envelope: &pb::Envelope) -> Result<(), ProtocolError> {
    if envelope.protocol_version != PROTOCOL_VERSION {
        return Err(ProtocolError::Version);
    }
    if envelope.body.is_none() {
        return Err(ProtocolError::MissingBody);
    }
    Ok(())
}

/// Decode one envelope after enforcing the byte cap; then validate its typed body.
/// Authentication, body validation and stateful guards belong to the caller.
pub fn decode_envelope(bytes: &[u8]) -> Result<pb::Envelope, ProtocolError> {
    if bytes.len() > limits::MAX_MESSAGE_BYTES {
        return Err(ProtocolError::TooLarge);
    }
    let envelope = pb::Envelope::decode(bytes).map_err(|_| ProtocolError::Decode)?;
    validate_header(&envelope)?;
    Ok(envelope)
}

/// Encode one envelope with the same header and byte limits as the decoder.
pub fn encode_envelope(envelope: &pb::Envelope) -> Result<Vec<u8>, ProtocolError> {
    validate_header(envelope)?;
    if envelope.encoded_len() > limits::MAX_MESSAGE_BYTES {
        return Err(ProtocolError::TooLarge);
    }
    Ok(envelope.encode_to_vec())
}
