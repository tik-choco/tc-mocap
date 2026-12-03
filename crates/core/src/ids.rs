use serde::{Deserialize, Serialize};

/// Stable id of a paired device (derived from its public key fingerprint by the pairing layer).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct DeviceId(pub u64);

/// One connection session (changes on every reconnect).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct SessionId(pub u64);

/// Incremented whenever a camera's geometry may have changed (moved, lens/resolution/crop
/// change, restart). Observations from an old epoch must not use the new calibration.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct CameraEpoch(pub u32);

/// A camera: `index` distinguishes streams on one device (USB cameras on the PC all
/// share the local device id).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct CameraKey {
    pub device: DeviceId,
    pub index: u32,
}

impl DeviceId {
    /// Device id used for cameras attached to the processing PC itself.
    pub const LOCAL: DeviceId = DeviceId(0);
}
