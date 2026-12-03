/// Static evidence status, not a claim of hardware verification.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GateStatus {
    /// The narrowly stated static requirement has supporting source evidence.
    Pass,
    /// The pinned implementation lacks a required control.
    Fail,
    /// Runtime evidence or integration work is still required.
    Unknown,
}

/// One transport privacy requirement.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Gate {
    /// Stable identifier for diagnostics and audit cross-references.
    pub id: &'static str,
    /// Current result for the pinned revision.
    pub status: GateStatus,
    /// A fixed diagnostic without endpoint, payload, or identity data.
    pub reason: &'static str,
}

/// Historical P0 evidence, retained for diagnostics; no longer blocks startup (ADR 0008).
pub const GATES: &[Gate] = &[
    Gate {
        id: "local-wss-config",
        status: GateStatus::Pass,
        reason: "explicit websocket mode and URL are supported",
    },
    Gate {
        id: "empty-ice-static",
        status: GateStatus::Pass,
        reason: "empty ICE server lists survive both session construction paths",
    },
    Gate {
        id: "empty-ice-runtime",
        status: GateStatus::Unknown,
        reason: "native and browser packet-capture tests have not run",
    },
    Gate {
        id: "nostr-build-disabled",
        status: GateStatus::Fail,
        reason: "Nostr has no build-time exclusion in the pinned runtimes",
    },
    Gate {
        id: "pre-socket-policy",
        status: GateStatus::Fail,
        reason: "no endpoint and interface admission hook before sockets open",
    },
    Gate {
        id: "effective-runtime-config",
        status: GateStatus::Fail,
        reason: "get_config reports stored config, not live per-peer configuration",
    },
    Gate {
        id: "explicit-room-target",
        status: GateStatus::Pass,
        reason: "room-scoped explicit peer sends exist",
    },
    Gate {
        id: "pc-connection-pinning",
        status: GateStatus::Fail,
        reason: "overlay topology may select other peers or routes",
    },
    Gate {
        id: "relay-disabled",
        status: GateStatus::Fail,
        reason: "hopCount does not disable forwarding or relayed ingress",
    },
    Gate {
        id: "storage-disabled",
        status: GateStatus::Fail,
        reason: "storage and peer replication have no complete off switch",
    },
    Gate {
        id: "peer-key-auth",
        status: GateStatus::Fail,
        reason: "no app admission hook binding paired keys to DTLS identity",
    },
    Gate {
        id: "selected-ice-path",
        status: GateStatus::Fail,
        reason: "selected candidate pair and path changes are not exposed by the app API",
    },
    Gate {
        id: "lan-reconnect",
        status: GateStatus::Unknown,
        reason: "WAN isolation, multiple interfaces, and ICE restart remain unverified",
    },
    Gate {
        id: "delivery-static",
        status: GateStatus::Pass,
        reason: "direct unreliable channels are unordered with zero retransmits",
    },
    Gate {
        id: "bounded-latest-queue",
        status: GateStatus::Fail,
        reason: "WASM app send queue has no capacity or oldest-frame eviction",
    },
    Gate {
        id: "privacy-runtime",
        status: GateStatus::Unknown,
        reason: "no-audio, no-recording, and log-redaction runtime tests have not run",
    },
];

/// Lists historical failed/unverified requirements; this does not block startup.
pub fn blocking_gates() -> impl Iterator<Item = &'static Gate> {
    GATES.iter().filter(|gate| gate.status != GateStatus::Pass)
}
