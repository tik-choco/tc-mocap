//! Authenticated phone-PC link over a private WebRTC transport.
//! Caller supplies Unix seconds and routes each instance to its bound peer only.

pub mod crypto;
mod invite;
mod state;

pub use crypto::{ByteStore, PcIdentity, SignalingSecret};
pub use invite::{Invite, ResumeRecord};
pub use state::{
    Action, ApprovedDevice, Context, DeviceLink, PcAuthority, PcLink, Purpose, Status,
};

/// Largest complete transport frame or protobuf application payload.
pub const MAX_FRAME: usize = 65_536;
/// Largest opaque application payload.
pub const MAX_PLAINTEXT: usize = MAX_FRAME;
/// Shared JavaScript-safe range for caller-provided Unix seconds.
pub const MAX_TIME: u64 = 9_007_199_254_740_991;

/// Transport delivery class; adapters map this to their own delivery enum.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Delivery {
    Reliable,
    Unreliable,
}

/// Stable errors contain no input bytes or secrets.
#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum Error {
    #[error("invalid link message or configuration")]
    Invalid,
    #[error("link authentication failed")]
    Authentication,
    #[error("link expired; re-handshake required")]
    Expired,
    #[error("device revoked")]
    Revoked,
    #[error("pairing rejected")]
    Rejected,
    #[error("link not ready")]
    NotReady,
    #[error("link frame too large")]
    TooLarge,
    #[error("key store failed")]
    Store,
    #[error("cryptographic operation failed")]
    Crypto,
    #[error("link closed")]
    Closed,
}
