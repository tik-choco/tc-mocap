use crate::{
    Error, SignalingSecret,
    crypto::{device_id, random, validate_public},
};
use base64::{Engine, engine::general_purpose::URL_SAFE_NO_PAD as B64};
use serde::{Deserialize, Serialize};

pub(crate) fn peer(value: &str) -> Result<(), Error> {
    if value.is_empty()
        || value.len() > 128
        || !value
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
    {
        Err(Error::Invalid)
    } else {
        Ok(())
    }
}
pub(crate) fn decode<const N: usize>(text: &str) -> Result<[u8; N], Error> {
    if text.len() != (N * 8).div_ceil(6)
        || !text
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
    {
        return Err(Error::Invalid);
    }
    let bytes = B64.decode(text).map_err(|_| Error::Invalid)?;
    if bytes.len() != N || B64.encode(&bytes) != text {
        return Err(Error::Invalid);
    }
    let mut out = [0; N];
    out.copy_from_slice(&bytes);
    Ok(out)
}
fn base_url(url: &str) -> Result<(), Error> {
    if url.len() > 2048
        || !url.starts_with("https://")
        || !url.is_ascii()
        || url
            .bytes()
            .any(|b| b <= 32 || b >= 127 || matches!(b, b'?' | b'#' | b'@' | b'\\'))
    {
        return Err(Error::Invalid);
    }
    let authority = url[8..].split('/').next().ok_or(Error::Invalid)?;
    if authority.is_empty()
        || !authority
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'.' | b'-' | b':'))
    {
        return Err(Error::Invalid);
    }
    let mut parts = authority.split(':');
    let host = parts.next().ok_or(Error::Invalid)?;
    if host.is_empty()
        || host
            .split('.')
            .any(|p| p.is_empty() || p.starts_with('-') || p.ends_with('-'))
    {
        return Err(Error::Invalid);
    }
    if let Some(port) = parts.next()
        && (port.is_empty()
            || !port.bytes().all(|b| b.is_ascii_digit())
            || port.parse::<u16>().ok().is_none_or(|p| p == 0))
    {
        return Err(Error::Invalid);
    }
    if parts.next().is_some() {
        return Err(Error::Invalid);
    }
    Ok(())
}

/// Single-use QR invitation. Debug deliberately omits the token.
#[derive(Clone)]
pub struct Invite {
    pub room: String,
    pub signaling_secret: SignalingSecret,
    pub pc_peer_id: String,
    pub pc_public_key: [u8; 65],
    pub expires_at: u64,
    pub(crate) token: [u8; 32],
}
impl std::fmt::Debug for Invite {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("Invite([redacted])")
    }
}
impl Drop for Invite {
    fn drop(&mut self) {
        self.token.fill(0)
    }
}
impl Invite {
    /// Generate a fresh 120-second invite for this PC and room.
    pub fn new(
        signaling_secret: SignalingSecret,
        pc_peer_id: String,
        pc_public_key: [u8; 65],
        now: u64,
    ) -> Result<Self, Error> {
        peer(&pc_peer_id)?;
        validate_public(&pc_public_key)?;
        if now > crate::MAX_TIME - 3600 {
            return Err(Error::Invalid);
        }
        Ok(Self {
            room: signaling_secret.room_id()?,
            signaling_secret,
            pc_peer_id,
            pc_public_key,
            expires_at: now.checked_add(120).ok_or(Error::Invalid)?,
            token: random()?,
        })
    }
    /// Encode all invitation secrets into the fragment, never a query.
    pub fn to_url(&self, pwa_url: &str) -> Result<String, Error> {
        base_url(pwa_url)?;
        peer(&self.pc_peer_id)?;
        validate_public(&self.pc_public_key)?;
        if self.room != self.signaling_secret.room_id()? {
            return Err(Error::Invalid);
        }
        if self.expires_at == 0 || self.expires_at > crate::MAX_TIME {
            return Err(Error::Invalid);
        }
        Ok(format!(
            "{pwa_url}#v=2&s={}&p={}&k={}&t={}&e={}",
            B64.encode(self.signaling_secret.expose()),
            self.pc_peer_id,
            B64.encode(self.pc_public_key),
            B64.encode(self.token),
            self.expires_at
        ))
    }
    /// Parse an unmodified canonical invitation URL, rejecting expired invites.
    pub fn parse(url: &str, now: u64) -> Result<Self, Error> {
        if url.len() > 2600 || now > crate::MAX_TIME - 3600 {
            return Err(Error::Invalid);
        }
        let (base, fragment) = url.split_once('#').ok_or(Error::Invalid)?;
        base_url(base)?;
        let mut values = std::collections::BTreeMap::new();
        for (index, field) in fragment.split('&').enumerate() {
            let (k, v) = field.split_once('=').ok_or(Error::Invalid)?;
            if ["v", "s", "p", "k", "t", "e"].get(index) != Some(&k)
                || values.insert(k, v).is_some()
            {
                return Err(Error::Invalid);
            }
        }
        if values.len() != 6 || values.get("v") != Some(&"2") {
            return Err(Error::Invalid);
        }
        let get = |key| values.get(key).copied().ok_or(Error::Invalid);
        let expiry = get("e")?;
        if expiry.is_empty()
            || expiry.starts_with('0')
            || !expiry.bytes().all(|b| b.is_ascii_digit())
        {
            return Err(Error::Invalid);
        }
        let expires_at = expiry.parse::<u64>().map_err(|_| Error::Invalid)?;
        if expires_at > crate::MAX_TIME {
            return Err(Error::Invalid);
        }
        if now >= expires_at || expires_at > now.checked_add(120).ok_or(Error::Invalid)? {
            return Err(Error::Expired);
        }
        let pc_peer_id = get("p")?.to_owned();
        peer(&pc_peer_id)?;
        let pc_public_key = decode(get("k")?)?;
        validate_public(&pc_public_key)?;
        let signaling_secret = SignalingSecret::from_bytes(decode(get("s")?)?);
        Ok(Self {
            room: signaling_secret.room_id()?,
            signaling_secret,
            pc_peer_id,
            pc_public_key,
            expires_at,
            token: decode(get("t")?)?,
        })
    }
}
/// Durable PC pin and private routing credential. Use owner-only storage.
#[derive(Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct ResumeRecord {
    pub version: u8,
    pub room: String,
    pub signaling_secret: String,
    pub pc_peer_id: String,
    pub pc_public_key: String,
    pub device_id: String,
}
impl std::fmt::Debug for ResumeRecord {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("ResumeRecord([redacted])")
    }
}
impl ResumeRecord {
    /// Create a record only after approval or a signed secret rotation.
    pub fn new(
        secret: &SignalingSecret,
        pc_peer_id: String,
        pc_public_key: [u8; 65],
        device_public: &[u8],
    ) -> Result<Self, Error> {
        Ok(Self {
            version: 2,
            room: secret.room_id()?,
            signaling_secret: B64.encode(secret.expose()),
            pc_peer_id,
            pc_public_key: B64.encode(pc_public_key),
            device_id: device_id(device_public).to_string(),
        })
    }
    /// Validate the pin, routing credential and local device identity.
    pub fn validate(&self, device_public: &[u8]) -> Result<(String, [u8; 65]), Error> {
        if self.version != 2 || self.device_id != device_id(device_public).to_string() {
            return Err(Error::Invalid);
        }
        peer(&self.pc_peer_id)?;
        if self.room != self.secret()?.room_id()? {
            return Err(Error::Invalid);
        }
        let public = decode(&self.pc_public_key)?;
        validate_public(&public)?;
        Ok((self.room.clone(), public))
    }
    /// Explicit credential access for protected transport setup.
    pub fn secret(&self) -> Result<SignalingSecret, Error> {
        Ok(SignalingSecret::from_bytes(decode(&self.signaling_secret)?))
    }
}
