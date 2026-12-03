//! Partial humanoid output in Unity coordinates, without pose logging or recording.

pub mod coords;
mod encoder;
mod sender;
mod solver;

pub use encoder::{MAX_DATAGRAM_BYTES, encode_frame, encode_frame_bundles};
pub use sender::{AuthorizedDestination, RateLimiter, VmcSink};
pub use solver::{
    Bone, BonePose, BoneSource, CalibrationState, HumanoidFrame, HumanoidSolver, NormalizedRest,
    VmcStatus, VrOverrides, normalize_height,
};

/// Payload-free output failures.
#[derive(Debug, thiserror::Error)]
pub enum VmcError {
    #[error("invalid or non-finite pose")]
    InvalidPose,
    #[error("invalid output configuration")]
    Configuration,
    #[error("frame requires multiple OSC bundles")]
    NeedsSplit,
    #[error("OSC encoding failed")]
    Encoding,
    #[error("destination is outside approved local scope")]
    AddressRejected,
    #[error("destination policy rejected output: {0}")]
    Policy(#[from] mocap_privacy_policy::Denied),
    #[error("UDP I/O failed: {0}")]
    Io(#[from] std::io::Error),
}
