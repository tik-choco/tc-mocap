//! Contract for authenticated direct mistlib communication.
//!
//! Invariants every backend must uphold (see `specs/privacy.md`):
//! - No public STUN/TURN, application-data relays or cloud fallback. Nostr relays
//!   and relay-list fetching carry signaling metadata only. If a direct LAN path
//!   cannot be established the backend reports failure.
//! - Application data is only exchanged with peers that completed pairing
//!   authentication and approval through mocap-link ([`PeerIdentity`]). All
//!   application bytes are end-to-end encrypted; routing IDs are not identities.
//!   Unauthenticated bytes never reach inference or calibration. Administration
//!   is loopback-only; no LAN HTTP/WSS server is exposed.
//! - Observation traffic uses [`Delivery::Unreliable`] with bounded queues;
//!   configuration/pairing uses `Reliable`. The raw mistlib queue evicts oldest
//!   observations; the authenticated handoff may drop a new observation when full.

use bytes::Bytes;
use mocap_core::DeviceId;
use serde::{Deserialize, Serialize};
use std::net::SocketAddr;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Delivery {
    /// Loss and reordering tolerated; stale data may be dropped by the backend.
    Unreliable,
    /// Ordered, retransmitted. For calibration, configuration, pairing.
    Reliable,
}

/// Opaque per-connection handle assigned by the backend.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct PeerHandle(pub u64);

/// Identity established by pairing (public-key fingerprint), never by room name,
/// IP address, mDNS name or a self-declared peer id.
#[derive(Debug, Clone, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct PeerIdentity {
    pub device: DeviceId,
    /// SHA-256 fingerprint of the device public key, lowercase hex.
    pub key_fingerprint: String,
}

/// The network path actually in use, as observed by the backend.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PathInfo {
    pub local: Option<SocketAddr>,
    pub remote: Option<SocketAddr>,
    /// True if any relay/overlay hop is involved (must be false for this product).
    pub relayed: bool,
}

#[derive(Debug, Clone)]
pub enum TransportEvent {
    Connected {
        peer: PeerHandle,
        identity: PeerIdentity,
        path: PathInfo,
    },
    /// Path changed (ICE restart, network change). Consumers re-validate destination policy.
    PathChanged {
        peer: PeerHandle,
        path: PathInfo,
    },
    Message {
        peer: PeerHandle,
        delivery: Delivery,
        payload: Bytes,
    },
    Disconnected {
        peer: PeerHandle,
        reason: String,
    },
}

#[derive(Debug, thiserror::Error)]
pub enum TransportError {
    #[error("backend unavailable: {0}")]
    Unavailable(String),
    #[error("destination rejected by privacy policy: {0}")]
    PolicyRejected(String),
    #[error("unknown peer")]
    UnknownPeer,
    #[error("message exceeds limit ({size} > {limit} bytes)")]
    TooLarge { size: usize, limit: usize },
    #[error("send queue full")]
    QueueFull,
    #[error("io: {0}")]
    Io(String),
}

pub trait TransportAdapter: Send + Sync {
    /// Short backend name for UI/diagnostics (e.g. "mistlib").
    fn kind(&self) -> &'static str;
    /// Start the backend; events are delivered on `events` (bounded by the caller).
    fn start(
        &self,
        events: tokio::sync::mpsc::Sender<TransportEvent>,
    ) -> Result<(), TransportError>;
    fn send(
        &self,
        peer: PeerHandle,
        delivery: Delivery,
        payload: Bytes,
    ) -> Result<(), TransportError>;
    fn close(&self, peer: PeerHandle, reason: &str);
    fn shutdown(&self);
}
