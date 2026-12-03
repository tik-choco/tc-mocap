//! Protocol primitives shared by state machines and interoperability vectors.
use crate::Error;
use base64::{Engine, engine::general_purpose::URL_SAFE_NO_PAD as B64};
use ring::{
    agreement, digest, hkdf, hmac,
    rand::{SecureRandom, SystemRandom},
    signature::{self, EcdsaKeyPair, KeyPair},
};

/// Caller-owned private byte storage. Implementations must protect PKCS#8 bytes.
pub trait ByteStore {
    /// Return an existing private key, or None for a fresh installation.
    fn load(&mut self) -> Result<Option<Vec<u8>>, Error>;
    /// Persist the private key before any invitation is displayed.
    fn save(&mut self, bytes: &[u8]) -> Result<(), Error>;
}

/// Long-lived signing identity, without filesystem access or secret Debug output.
pub struct PcIdentity {
    key: EcdsaKeyPair,
}
impl PcIdentity {
    /// Generate an identity and return private storage bytes separately.
    pub fn generate() -> Result<(Self, Vec<u8>), Error> {
        let doc = EcdsaKeyPair::generate_pkcs8(
            &signature::ECDSA_P256_SHA256_FIXED_SIGNING,
            &SystemRandom::new(),
        )
        .map_err(|_| Error::Crypto)?;
        Ok((Self::from_pkcs8(doc.as_ref())?, doc.as_ref().to_vec()))
    }
    /// Import caller-protected PKCS#8 signing key bytes.
    pub fn from_pkcs8(bytes: &[u8]) -> Result<Self, Error> {
        Ok(Self {
            key: EcdsaKeyPair::from_pkcs8(
                &signature::ECDSA_P256_SHA256_FIXED_SIGNING,
                bytes,
                &SystemRandom::new(),
            )
            .map_err(|_| Error::Crypto)?,
        })
    }
    /// Load or durably create the installation identity.
    pub fn load_or_create(store: &mut impl ByteStore) -> Result<Self, Error> {
        if let Some(mut bytes) = store.load()? {
            let result = Self::from_pkcs8(&bytes);
            bytes.fill(0);
            return result;
        }
        let (identity, mut bytes) = Self::generate()?;
        let result = store.save(&bytes);
        bytes.fill(0);
        result?;
        Ok(identity)
    }
    /// Uncompressed SEC1 public key.
    pub fn public_key(&self) -> [u8; 65] {
        let mut out = [0; 65];
        out.copy_from_slice(self.key.public_key().as_ref());
        out
    }
    /// Sign the supplied transcript digest using P1363 ECDSA-P256-SHA256.
    pub fn sign(&self, message: &[u8]) -> Result<[u8; 64], Error> {
        let sig = self
            .key
            .sign(&SystemRandom::new(), message)
            .map_err(|_| Error::Crypto)?;
        let mut out = [0; 64];
        out.copy_from_slice(sig.as_ref());
        Ok(out)
    }
}

/// SHA-256 of an exact protocol byte string.
pub fn hash(bytes: &[u8]) -> [u8; 32] {
    let mut out = [0; 32];
    out.copy_from_slice(digest::digest(&digest::SHA256, bytes).as_ref());
    out
}
/// Cryptographically random fixed-size bytes.
pub fn random<const N: usize>() -> Result<[u8; N], Error> {
    let mut out = [0; N];
    SystemRandom::new()
        .fill(&mut out)
        .map_err(|_| Error::Crypto)?;
    Ok(out)
}
/// Verify a P1363 signature; malformed public points fail closed.
pub fn verify(public: &[u8], message: &[u8], sig: &[u8]) -> Result<(), Error> {
    signature::UnparsedPublicKey::new(&signature::ECDSA_P256_SHA256_FIXED, public)
        .verify(message, sig)
        .map_err(|_| Error::Authentication)
}
/// Validate a full P-256 point, including curve membership.
pub fn validate_public(public: &[u8]) -> Result<(), Error> {
    if public.len() != 65 || public[0] != 4 {
        return Err(Error::Invalid);
    }
    // ring has no standalone SEC1 parser. This validates curve membership only;
    // no agreement key enters the link protocol.
    let key = agreement::EphemeralPrivateKey::generate(&agreement::ECDH_P256, &SystemRandom::new())
        .map_err(|_| Error::Crypto)?;
    agreement::agree_ephemeral(
        key,
        &agreement::UnparsedPublicKey::new(&agreement::ECDH_P256, public),
        |_| (),
    )
    .map_err(|_| Error::Invalid)
}
/// Compatibility device id: first eight SHA-256 bytes interpreted big endian.
pub fn device_id(public: &[u8]) -> u64 {
    let digest = hash(public);
    let mut out = [0; 8];
    out.copy_from_slice(&digest[..8]);
    u64::from_be_bytes(out)
}
/// Human confirmation code bound to both signed identities and fresh nonces.
pub fn sas(th3: &[u8; 32]) -> String {
    let digest = hash(&[b"sas".as_slice(), th3].concat());
    let mut out = [0; 4];
    out.copy_from_slice(&digest[..4]);
    format!("{:06}", u32::from_be_bytes(out) % 1_000_000)
}
/// Exact length-prefixed transcript binding to room and transport peer ids.
pub fn transcript(
    room: &str,
    pc_peer: &str,
    device_peer: &str,
    hello: &[u8],
    server_unsigned: &[u8],
) -> [u8; 32] {
    let mut bytes = b"tc-mocap link v2".to_vec();
    for part in [room.as_bytes(), pc_peer.as_bytes(), device_peer.as_bytes()] {
        bytes.extend_from_slice(&(part.len() as u16).to_be_bytes());
        bytes.extend_from_slice(part);
    }
    bytes.extend_from_slice(hello);
    bytes.extend_from_slice(server_unsigned);
    hash(&bytes)
}
/// Pairing token MAC; token never traverses the transport.
pub fn pair_mac(token: &[u8; 32], th3: &[u8; 32]) -> [u8; 32] {
    let mut out = [0; 32];
    out.copy_from_slice(hmac::sign(&hmac::Key::new(hmac::HMAC_SHA256, token), th3).as_ref());
    out
}
pub(crate) fn verify_mac(token: &[u8; 32], th3: &[u8; 32], mac: &[u8]) -> Result<(), Error> {
    hmac::verify(&hmac::Key::new(hmac::HMAC_SHA256, token), th3, mac)
        .map_err(|_| Error::Authentication)
}
struct KeyLen;
impl hkdf::KeyType for KeyLen {
    fn len(&self) -> usize {
        32
    }
}
/// Derive a transport secret with empty salt and an exact protocol info label.
fn derive(secret: &[u8; 32], info: &[u8]) -> Result<[u8; 32], Error> {
    let salt = hkdf::Salt::new(hkdf::HKDF_SHA256, &[]);
    let prk = salt.extract(secret);
    let infos = [info];
    let mut out = [0; 32];
    prk.expand(&infos, KeyLen)
        .map_err(|_| Error::Crypto)?
        .fill(&mut out)
        .map_err(|_| Error::Crypto)?;
    Ok(out)
}
/// Mistlib signaling PSK, independent of the room derivation.
pub fn transport_psk(secret: &[u8; 32]) -> Result<[u8; 32], Error> {
    derive(secret, b"tc-mocap mistlib psk v2")
}
/// Exactly the first 22 base64url characters of a full 32-byte HKDF output.
/// This is a string, not a canonical encoding of a 16-byte value.
pub fn routing_room(secret: &[u8; 32]) -> Result<String, Error> {
    Ok(B64.encode(derive(secret, b"tc-mocap room v2")?)[..22].to_owned())
}
/// Digest binding an authenticated control to this exact handshake.
pub fn control_hash(domain: &[u8], th3: &[u8; 32], body: &[u8]) -> [u8; 32] {
    hash(&[domain, th3, body].concat())
}

/// Private signaling credential. Callers must use owner-only storage.
#[derive(Clone, PartialEq, Eq)]
pub struct SignalingSecret([u8; 32]);
impl SignalingSecret {
    /// Generate a fresh cryptographically random credential.
    pub fn generate() -> Result<Self, Error> {
        Ok(Self(random()?))
    }
    /// Import exactly 32 caller-protected bytes.
    pub fn from_bytes(bytes: [u8; 32]) -> Self {
        Self(bytes)
    }
    /// Explicit secret access for protected persistence and transport setup.
    pub fn expose(&self) -> &[u8; 32] {
        &self.0
    }
    /// Derive the mistlib signaling PSK.
    pub fn derive_psk(&self) -> Result<[u8; 32], Error> {
        transport_psk(&self.0)
    }
    /// Derive the private routing room identifier.
    pub fn room_id(&self) -> Result<String, Error> {
        routing_room(&self.0)
    }
}
impl std::fmt::Debug for SignalingSecret {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("SignalingSecret([redacted])")
    }
}
impl Drop for SignalingSecret {
    fn drop(&mut self) {
        self.0.fill(0);
    }
}
