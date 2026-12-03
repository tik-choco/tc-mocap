//! Installation identity and serialized approval persistence.
use crate::{Config, Error, Result};
use base64::{Engine, engine::general_purpose::URL_SAFE_NO_PAD as B64};
use mocap_link::{ByteStore, PcAuthority, PcIdentity, SignalingSecret};
use mocap_transport_mistlib::{ApprovalStore, LinkedTransport, SecretStore, generate_peer_id};
use serde::{Deserialize, Serialize};
use std::{path::PathBuf, sync::Arc};

struct KeyStore(PathBuf);
impl ByteStore for KeyStore {
    fn load(&mut self) -> std::result::Result<Option<Vec<u8>>, mocap_link::Error> {
        match mocap_local_server::read_private(&self.0) {
            Ok(bytes) => Ok(Some(bytes)),
            Err(mocap_local_server::Error::Io(e)) if e.kind() == std::io::ErrorKind::NotFound => {
                Ok(None)
            }
            Err(_) => Err(mocap_link::Error::Store),
        }
    }
    fn save(&mut self, bytes: &[u8]) -> std::result::Result<(), mocap_link::Error> {
        mocap_local_server::write_private(&self.0, bytes).map_err(|_| mocap_link::Error::Store)
    }
}
#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Routing {
    version: u8,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    room: Option<String>,
    pc_peer_id: String,
}
/// Private stores restored before accepting any resumed session.
pub(crate) struct Installation {
    pub identity: Arc<PcIdentity>,
    pub authority: PcAuthority,
    pub room: SignalingSecret,
    pub pc_peer_id: String,
    pub persist: ApprovalStore,
    persist_secret: SecretStore,
}
impl Installation {
    pub fn load(config: &Config) -> Result<Self> {
        std::fs::create_dir_all(&config.data_dir)?;
        let identity =
            PcIdentity::load_or_create(&mut KeyStore(config.data_dir.join("pc-identity.pkcs8")))
                .map_err(|_| Error::Invalid("private identity store failed"))?;
        let routing_path = config.data_dir.join("link-routing.json");
        let mut routing: Routing = match mocap_local_server::read_private(&routing_path) {
            Ok(bytes) => serde_json::from_slice(&bytes)?,
            Err(mocap_local_server::Error::Io(e)) if e.kind() == std::io::ErrorKind::NotFound => {
                let routing = Routing {
                    version: 2,
                    room: None,
                    pc_peer_id: generate_peer_id()
                        .map_err(|_| Error::Invalid("randomness unavailable"))?,
                };
                mocap_local_server::write_private(&routing_path, &serde_json::to_vec(&routing)?)?;
                routing
            }
            Err(e) => return Err(e.into()),
        };
        if !matches!(routing.version, 1 | 2) {
            return Err(Error::Invalid("invalid saved routing"));
        }
        if routing.version == 1 {
            let old_room = routing
                .room
                .as_deref()
                .ok_or(Error::Invalid("invalid saved routing"))?;
            let decoded = B64
                .decode(old_room)
                .map_err(|_| Error::Invalid("invalid saved routing"))?;
            if decoded.len() != 16 || B64.encode(&decoded) != old_room {
                return Err(Error::Invalid("invalid saved routing"));
            }
            routing.version = 2;
            routing.room = None;
            mocap_local_server::write_private(&routing_path, &serde_json::to_vec(&routing)?)?;
        } else if routing.room.is_some() {
            return Err(Error::Invalid("invalid saved routing"));
        }
        let secret_path = config.data_dir.join("signaling-secret.bin");
        let mut secret_store = KeyStore(secret_path.clone());
        let room = match secret_store
            .load()
            .map_err(|_| Error::Invalid("private signaling store failed"))?
        {
            Some(mut bytes) => {
                let secret: std::result::Result<[u8; 32], _> = bytes.as_slice().try_into();
                bytes.fill(0);
                SignalingSecret::from_bytes(
                    secret.map_err(|_| Error::Invalid("invalid saved signaling secret"))?,
                )
            }
            None => {
                let secret = SignalingSecret::generate()
                    .map_err(|_| Error::Invalid("randomness unavailable"))?;
                secret_store
                    .save(secret.expose())
                    .map_err(|_| Error::Invalid("private signaling store failed"))?;
                secret
            }
        };
        let persist_secret: SecretStore = Arc::new(move |secret| {
            mocap_local_server::write_private(&secret_path, secret.expose())
                .map_err(|_| mocap_link::Error::Store)
        });
        let authority = PcAuthority::new();
        // Unreleased v1 pairings must be paired again under the private v2 PSK.
        let approved_path = config.data_dir.join("approved-devices-v2.json");
        match mocap_local_server::read_private(&approved_path) {
            Ok(bytes) => authority
                .restore(serde_json::from_slice(&bytes)?)
                .map_err(|_| Error::Invalid("invalid saved approvals"))?,
            Err(mocap_local_server::Error::Io(e)) if e.kind() == std::io::ErrorKind::NotFound => {}
            Err(e) => return Err(e.into()),
        }
        let persist: ApprovalStore = Arc::new(move |devices| {
            let bytes = serde_json::to_vec(devices).map_err(|_| mocap_link::Error::Store)?;
            mocap_local_server::write_private(&approved_path, &bytes)
                .map_err(|_| mocap_link::Error::Store)
        });
        Ok(Self {
            identity: Arc::new(identity),
            authority,
            room,
            pc_peer_id: routing.pc_peer_id,
            persist,
            persist_secret,
        })
    }
    pub fn native(
        self,
        config: &Config,
    ) -> std::result::Result<LinkedTransport, mocap_transport_mistlib::LinkedError> {
        LinkedTransport::native_v2(
            config.mistlib.clone(),
            self.identity,
            self.authority,
            self.room,
            self.pc_peer_id,
            self.persist,
            self.persist_secret,
        )
    }
}
pub(crate) fn now() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |t| t.as_secs())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeMap;
    #[test]
    fn installation_identity_routing_and_approvals_survive_restart_and_corruption_fails() {
        let dir = std::env::temp_dir().join(format!(
            "mocap-link-store-{}-{}",
            std::process::id(),
            B64.encode(mocap_link::crypto::random::<8>().unwrap())
        ));
        let config = Config {
            data_dir: dir.clone(),
            ..Default::default()
        };
        let first = Installation::load(&config).unwrap();
        let device = PcIdentity::generate().unwrap().0;
        let id = mocap_link::crypto::device_id(&device.public_key());
        let mut approvals = BTreeMap::new();
        approvals.insert(
            id,
            mocap_link::ApprovedDevice {
                public_key: device.public_key().to_vec(),
                label: "phone".into(),
            },
        );
        (first.persist)(&approvals).unwrap();
        let restored = Installation::load(&config).unwrap();
        assert_eq!(first.room, restored.room);
        assert_eq!(first.pc_peer_id, restored.pc_peer_id);
        assert_eq!(first.identity.public_key(), restored.identity.public_key());
        assert_eq!(
            restored.authority.approved().unwrap()[&id].public_key,
            device.public_key()
        );
        mocap_local_server::write_private(&dir.join("approved-devices-v2.json"), b"invalid")
            .unwrap();
        assert!(Installation::load(&config).is_err());
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn v1_approvals_are_not_restored_and_rotation_survives_restart() {
        let dir = std::env::temp_dir().join(format!(
            "mocap-link-migrate-{}-{}",
            std::process::id(),
            B64.encode(mocap_link::crypto::random::<8>().unwrap())
        ));
        std::fs::create_dir_all(&dir).unwrap();
        let config = Config {
            data_dir: dir.clone(),
            ..Default::default()
        };
        let legacy = Routing {
            version: 1,
            room: Some(B64.encode([7; 16])),
            pc_peer_id: "pc-example".into(),
        };
        mocap_local_server::write_private(
            &dir.join("link-routing.json"),
            &serde_json::to_vec(&legacy).unwrap(),
        )
        .unwrap();
        // Even an unusable legacy approval file is not a v2 credential.
        mocap_local_server::write_private(&dir.join("approved-devices.json"), b"legacy").unwrap();
        let installation = Installation::load(&config).unwrap();
        assert!(installation.authority.approved().unwrap().is_empty());
        assert_eq!(installation.pc_peer_id, "pc-example");
        let next = SignalingSecret::generate().unwrap();
        (installation.persist_secret)(&next).unwrap();
        let restored = Installation::load(&config).unwrap();
        assert_eq!(restored.room, next);
        assert_ne!(restored.room, installation.room);
        let settings = serde_json::to_string(&config).unwrap();
        assert!(!settings.contains(&B64.encode(next.expose())));
        mocap_local_server::write_private(&dir.join("signaling-secret.bin"), b"invalid").unwrap();
        assert!(Installation::load(&config).is_err());
        std::fs::remove_dir_all(dir).unwrap();
    }
}
