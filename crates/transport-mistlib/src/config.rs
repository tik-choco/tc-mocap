use base64::{Engine, engine::general_purpose::URL_SAFE_NO_PAD};
use mocap_link::SignalingSecret;
use rand::{TryRngCore, rngs::OsRng};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use url::{Host, Url};

use crate::MistlibError;

/// Nostr settings. Production credentials are injected from the private installation secret.
#[derive(Clone, Serialize, Deserialize)]
#[serde(default, rename_all = "camelCase", deny_unknown_fields)]
pub struct NostrSignaling {
    pub relays: Vec<String>,
    #[serde(deserialize_with = "discard_legacy_salt")]
    pub invite_salt: String,
    #[serde(skip_serializing, deserialize_with = "discard_legacy_code")]
    pub invite_code: String,
    pub discovery_kind: u32,
    pub message_kind: u32,
    pub ttl_seconds: u64,
}

fn discard_legacy_salt<'de, D: serde::Deserializer<'de>>(
    deserializer: D,
) -> Result<String, D::Error> {
    let _ = String::deserialize(deserializer)?;
    Ok("tc-mocap-v2".into())
}
fn discard_legacy_code<'de, D: serde::Deserializer<'de>>(
    deserializer: D,
) -> Result<String, D::Error> {
    let _ = String::deserialize(deserializer)?;
    Ok(String::new())
}

impl Default for NostrSignaling {
    fn default() -> Self {
        Self {
            relays: Vec::new(),
            invite_salt: "tc-mocap-v2".into(),
            invite_code: String::new(),
            discovery_kind: 25049,
            message_kind: 25050,
            ttl_seconds: 600,
        }
    }
}

/// Product configuration. ICE and overlay hops must remain empty/zero.
#[derive(Clone, Serialize, Deserialize)]
#[serde(default, rename_all = "camelCase", deny_unknown_fields)]
pub struct MistlibConfig {
    pub signaling: NostrSignaling,
    pub ice_servers: Vec<Value>,
    pub max_connection_count: u32,
    pub hop_count: u32,
    pub aoi_range: f32,
    pub max_message_bytes: u32,
    pub storage_max_capacity_mb: u64,
}

impl Default for MistlibConfig {
    fn default() -> Self {
        Self {
            signaling: NostrSignaling::default(),
            ice_servers: Vec::new(),
            max_connection_count: 8,
            hop_count: 0,
            aoi_range: 100.0,
            max_message_bytes: 65536,
            storage_max_capacity_mb: 0,
        }
    }
}

impl MistlibConfig {
    /// Generates every field in the pinned upstream FlatConfig representation.
    pub fn config_json(&self) -> Result<Value, MistlibError> {
        self.validate()?;
        if self.signaling.invite_code.is_empty() {
            return Err(MistlibError::Config);
        }
        let mut nostr = serde_json::to_value(&self.signaling).map_err(|_| MistlibError::Config)?;
        nostr["inviteCode"] = json!(self.signaling.invite_code);
        nostr["maxClockSkewSeconds"] = json!(300);
        Ok(self.flat_json("", json!({"mode":"nostr_auto", "nostr":nostr})))
    }

    /// Checks public policy without requiring private runtime credentials.
    pub fn validate_policy(&self) -> Result<(), MistlibError> {
        self.validate()
    }

    /// Replaces any supplied public or stale credential with an installation-specific PSK.
    /// This value is runtime-only and must never be saved as the public product configuration.
    pub fn with_signaling_secret(&self, secret: &SignalingSecret) -> Result<Self, MistlibError> {
        self.validate()?;
        let mut config = self.clone();
        config.signaling.invite_salt = "tc-mocap-v2".into();
        config.signaling.invite_code =
            URL_SAFE_NO_PAD.encode(secret.derive_psk().map_err(|_| MistlibError::Config)?);
        Ok(config)
    }

    fn validate(&self) -> Result<(), MistlibError> {
        let s = &self.signaling;
        if !self.ice_servers.is_empty()
            || self.hop_count != 0
            || !(1..=8).contains(&self.max_connection_count)
            || self.max_message_bytes != 65536
            || self.storage_max_capacity_mb != 0
            || !self.aoi_range.is_finite()
            || self.aoi_range <= 0.0
            || s.invite_salt.is_empty()
            || s.invite_salt.len() > 256
            || s.invite_code.len() > 256
            || s.discovery_kind == s.message_kind
            || !(1..=3600).contains(&s.ttl_seconds)
            || s.relays.len() > 16
            || s.relays.iter().any(|r| !valid_relay(r))
        {
            return Err(MistlibError::Config);
        }
        Ok(())
    }

    /// Loopback WebSocket signaling for offline diagnostics only.
    /// Production callers should use `config_json`; no remote URL is accepted here.
    #[doc(hidden)]
    pub fn loopback_test_config(&self, port: u16) -> Result<Value, MistlibError> {
        self.validate()?;
        if port == 0 {
            return Err(MistlibError::Config);
        }
        Ok(self.flat_json(
            &format!("ws://127.0.0.1:{port}"),
            json!({"mode":"websocket", "nostr":null}),
        ))
    }

    fn flat_json(&self, url: &str, signaling: Value) -> Value {
        json!({
            "signalingUrl": url,
            "signaling": signaling,
            "iceServers": [],
            "webrtcConnectionTimeoutMs": 15000,
            "webrtcDeferConnectionWatchdogUntilNegotiated": true,
            "webrtcBufferEarlyIceCandidates": true,
            // Device links are WebRTC only; never negotiate the native ICE+QUIC link.
            "webrtcIceQuic": false,
            "webrtcSctpCongestion": "reno",
            "maxConnectionCount": self.max_connection_count,
            "connectionBalancerIntervalSeconds": 2.0_f32,
            "expireSeconds": 10.0_f32,
            "aoiRange": self.aoi_range,
            "hopCount": 0,
            "forceDisconnectCount": 0,
            "maxMessageBytes": 65536,
            "storageMaxCapacityMb": 0,
            "storageSpatialRetentionRadius": 100.0_f32,
            "storageSpatialDecayEnabled": false,
            "storageSpatialDecayIntervalSecs": 60,
            "storageSpatialDecayMaxProbability": 0.0_f32,
            "storageTransfer": mistlib::config::StorageTransferConfig::default(),
            "heartbeatIntervalSeconds": 1.0_f32,
            "nodeListIntervalSeconds": 2.0_f32,
            "pingIntervalSeconds": 1.0_f32,
            "pingTimeoutCount": 5,
            "spatialDistanceLayers": 1,
            "spatialDensityResolution": 6,
            "spatialDensityEncoding": "byte",
            "spatialPartitionType": "dodecahedron",
            "directionThreshold": 0.0_f32,
            "connectionMode": "node_list_aoi_guard",
            "nodeListExchangeMode": "pull"
        })
    }
}

fn valid_relay(relay: &str) -> bool {
    if relay.len() > 2048 || relay.chars().any(char::is_whitespace) {
        return false;
    }
    if relay.starts_with("wss://") {
        return true;
    }
    relay.starts_with("ws://")
        && Url::parse(relay).ok().is_some_and(|url| match url.host() {
            Some(Host::Domain(host)) => host == "localhost",
            Some(Host::Ipv4(ip)) => ip.is_loopback(),
            Some(Host::Ipv6(ip)) => ip.is_loopback(),
            None => false,
        })
}

/// Compares the complete flat representation, including types and extra fields.
pub fn verify_effective_config(intended: &Value, effective: &Value) -> Result<(), MistlibError> {
    if intended == effective {
        Ok(())
    } else {
        Err(MistlibError::EffectiveConfigMismatch)
    }
}

pub(crate) fn validate_id(id: &str) -> Result<(), MistlibError> {
    if id.is_empty()
        || id.len() > 128
        || id == "server"
        || !id
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'-' | b'_'))
    {
        Err(MistlibError::InvalidId)
    } else {
        Ok(())
    }
}

fn random_id(prefix: &str) -> Result<String, MistlibError> {
    let mut entropy = [0; 16];
    OsRng
        .try_fill_bytes(&mut entropy)
        .map_err(|_| MistlibError::RandomnessUnavailable)?;
    let hex = entropy
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect::<String>();
    Ok(format!("{prefix}{hex}"))
}

/// Generates a dedicated room with 128 bits of OS randomness.
pub fn generate_room_id() -> Result<String, MistlibError> {
    random_id("tc-mocap-")
}
/// Generates an ephemeral desktop peer id with 128 bits of OS randomness.
pub fn generate_peer_id() -> Result<String, MistlibError> {
    random_id("tcm-pc-")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn flat_config_matches_upstream_parser_and_full_readback() {
        let mut config = MistlibConfig::default();
        config.signaling.relays = vec!["wss://relay.example".into(), "ws://localhost:7000".into()];
        let intended = config
            .with_signaling_secret(&SignalingSecret::from_bytes([7; 32]))
            .unwrap()
            .config_json()
            .unwrap();
        let mut upstream = mistlib::config::Config::new_default();
        upstream.update_from_json(&intended.to_string()).unwrap();
        let effective: Value = serde_json::from_str(&upstream.to_json_string()).unwrap();
        verify_effective_config(&intended, &effective).unwrap();
        assert_eq!(effective["signaling"]["mode"], "nostr_auto");
        assert_eq!(effective["webrtcIceQuic"], false);
        assert_eq!(intended["signaling"]["nostr"]["inviteSalt"], "tc-mocap-v2");
        assert_eq!(
            intended["signaling"]["nostr"]["inviteCode"]
                .as_str()
                .unwrap()
                .len(),
            43
        );
        for field in intended.as_object().unwrap().keys() {
            let mut changed = effective.clone();
            changed.as_object_mut().unwrap().remove(field);
            assert!(verify_effective_config(&intended, &changed).is_err());
            let mut changed = effective.clone();
            changed[field] = json!("wrong");
            assert!(verify_effective_config(&intended, &changed).is_err());
        }
        let mut extra = effective;
        extra["extra"] = json!(true);
        assert!(verify_effective_config(&intended, &extra).is_err());
    }

    #[test]
    fn runtime_secret_overrides_legacy_config_and_is_never_serialized() {
        let legacy: MistlibConfig = serde_json::from_value(json!({"signaling":{
            "inviteSalt":"tik-choco-v1", "inviteCode":"tik-choco-public-v1"
        }}))
        .unwrap();
        assert!(legacy.config_json().is_err());
        assert_eq!(legacy.signaling.invite_salt, "tc-mocap-v2");
        legacy.validate_policy().unwrap();
        let a = legacy
            .with_signaling_secret(&SignalingSecret::from_bytes([7; 32]))
            .unwrap();
        let b = legacy
            .with_signaling_secret(&SignalingSecret::from_bytes([8; 32]))
            .unwrap();
        assert_ne!(a.signaling.invite_code, b.signaling.invite_code);
        let serialized = serde_json::to_value(&a).unwrap();
        assert!(serialized["signaling"].get("inviteCode").is_none());
        assert_eq!(a.config_json().unwrap()["hopCount"], 0);
        assert_eq!(a.config_json().unwrap()["iceServers"], json!([]));
    }

    #[test]
    fn denies_unsafe_settings_and_unknown_input_fields() {
        for patch in [
            json!({"iceServers":[{"urls":["stun:example.com"]}]}),
            json!({"hopCount":1}),
            json!({"maxConnectionCount":9}),
            json!({"maxMessageBytes":65537}),
            json!({"storageMaxCapacityMb":1}),
            json!({"aoiRange":0}),
            json!({"signaling":{"ttlSeconds":0}}),
            json!({"signaling":{"relays":["ws://localhost.example:7000"]}}),
        ] {
            let config: MistlibConfig = serde_json::from_value(patch).unwrap();
            assert!(config.validate_policy().is_err());
        }
        assert!(
            serde_json::from_value::<MistlibConfig>(json!({"signalingUrl":"ws://example.com"}))
                .is_err()
        );
        let config = MistlibConfig {
            aoi_range: f32::NAN,
            ..MistlibConfig::default()
        };
        assert!(config.validate_policy().is_err());
        assert!(config.loopback_test_config(0).is_err());
    }

    #[test]
    fn random_ids_are_scoped_and_never_broadcast() {
        for generator in [generate_room_id, generate_peer_id] {
            let a = generator().unwrap();
            assert_ne!(a, generator().unwrap());
            validate_id(&a).unwrap();
            let hex = a.rsplit('-').next().unwrap();
            assert_eq!(hex.len(), 32);
            assert!(
                hex.bytes()
                    .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
            );
        }
        for id in ["", "server", "with space", "a/b", "日本語"] {
            assert!(validate_id(id).is_err());
        }
    }
}
