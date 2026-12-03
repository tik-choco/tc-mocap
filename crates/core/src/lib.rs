//! Shared contract for every `mocap-*` crate.
//!
//! Conventions (see `specs/conventions.md`):
//! - Internal 3D: metres, right-handed, +X right, +Y up, +Z backward, unit quaternions.
//! - Camera: image +u right, +v down; optical frame +Z forward (OpenCV convention).
//!   `x_cam = R * x_world + t` where `(R, t)` is [`Extrinsics`].
//! - Image coordinates exchanged between crates are pixels of the *unmirrored*,
//!   *distorted* image that the camera's intrinsics were calibrated on.
//! - Host time is a process-local monotonic nanosecond counter ([`HostTime`]).

pub mod camera;
pub mod detail;
pub mod ids;
pub mod joint;
pub mod pose;
pub mod time;
pub mod traits;

pub use camera::{CameraModel, Distortion, Extrinsics, ImageSize, Intrinsics};
pub use detail::{
    DETAIL_COUNT, DetailObservation2D, DetailPoint, HAND_POINT_COUNT, HandEstimate, HandSide,
    HeadEstimate, HeadSource,
};
pub use ids::{CameraEpoch, CameraKey, DeviceId, SessionId};
pub use joint::{JOINT_COUNT, Joint};
pub use pose::{
    Observation2D, Pose2DObservation, Pose3, TrackerPose, TrackerRole, TrackingMode,
    TrackingQuality, VrDevice, VrPoseSample,
};
pub use time::{ClockId, ClockMapping, HostClock, HostTime, TimestampKind};
pub use traits::{TrackerSink, VrPoseSource};

pub type Vec3 = nalgebra::Vector3<f64>;
pub type Point3 = nalgebra::Point3<f64>;
pub type Quat = nalgebra::UnitQuaternion<f64>;
pub type Mat3 = nalgebra::Matrix3<f64>;
