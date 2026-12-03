//! OSC tracker output, head/wrist input and OSCQuery.

pub mod coords;
pub mod osc_in;
pub mod osc_out;
pub mod oscquery;

mod network;

pub use network::{AddressPolicy, OscTarget};

/// Bridge failures with payload-free error messages.
#[derive(Debug, thiserror::Error)]
pub enum BridgeError {
    #[error("network I/O failed: {0}")]
    Io(#[from] std::io::Error),
    #[error("address is outside the approved local scope")]
    AddressRejected,
    #[error("invalid bridge configuration")]
    Configuration,
    #[error("invalid OSC packet")]
    InvalidOsc,
    #[error("invalid or non-finite pose")]
    InvalidPose,
    #[error("no current OSC target")]
    NoTarget,
    #[error("OSCQuery response is invalid or unsupported")]
    InvalidHttp,
    #[error("OSCQuery request timed out")]
    Timeout,
    #[error("mDNS operation failed")]
    Mdns,
    #[error("shared bridge state unavailable")]
    State,
}
