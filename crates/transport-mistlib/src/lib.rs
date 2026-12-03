//! Raw mistlib-native transport. Every record must pass mocap-link authentication
//! before use by inference or calibration. Peer/room ids are not identities.
//! See README.md for upstream observability and lifecycle limitations.
mod config;
mod gates;
mod linked;
mod node;

pub use linked::{
    ApprovalStore, DeviceInfo, InviteInfo, LinkStatus, LinkedError, LinkedTransport, PairingState,
    PendingInfo, RawSend, SecretStore,
};

pub use config::{
    MistlibConfig, NostrSignaling, generate_peer_id, generate_room_id, verify_effective_config,
};
// Historical P0 evidence, retained for the existing desktop diagnostics API.
pub use gates::{GATES, Gate, GateStatus, blocking_gates};
pub use mocap_transport::Delivery;
pub use node::{MistlibNode, RawEvent, SignalingState};

/// The exact upstream revision used by both endpoints.
pub const MISTLIB_REVISION: &str = "0f5fd9e18a6a154fa8b826fd9a8c2fed8d8980a8";

/// Redacted transport errors; never contain payloads, SDP, or supplied ids.
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum MistlibError {
    #[error("invalid mistlib policy configuration")]
    Config,
    #[error("effective mistlib configuration differs from intended values")]
    EffectiveConfigMismatch,
    #[error("invalid room or peer id")]
    InvalidId,
    #[error("operating system randomness unavailable")]
    RandomnessUnavailable,
    #[error("mistlib node already running in this process")]
    AlreadyRunning,
    #[error("mistlib runtime failed")]
    Runtime,
    #[error("mistlib room creation timed out")]
    JoinTimeout,
    #[error("node stopped")]
    Stopped,
    #[error("peer is not directly connected")]
    UnknownPeer,
    #[error("message exceeds transport limit")]
    TooLarge,
    #[error("reliable send queue full")]
    QueueFull,
    #[error("unreliable send superseded by newer data")]
    Superseded,
    #[error("direct send failed or timed out")]
    SendFailed,
}
