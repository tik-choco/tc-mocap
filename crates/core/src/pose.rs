use crate::{CameraEpoch, CameraKey, HostTime, ImageSize, Joint, Quat, Vec3};
use serde::{Deserialize, Serialize};

/// Rigid pose in the internal frame (metres, right-handed, +X right, +Y up, +Z back).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Pose3 {
    pub position: Vec3,
    pub rotation: Quat,
}

impl Pose3 {
    pub fn identity() -> Self {
        Self {
            position: Vec3::zeros(),
            rotation: Quat::identity(),
        }
    }
}

/// One 2D joint detection in pixels of the unmirrored, distorted calibration image.
/// Joints that were not detected are *absent*, never zero-filled.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Observation2D {
    pub joint: Joint,
    pub u: f32,
    pub v: f32,
    /// Raw model score. Not a calibrated probability; not comparable across models.
    pub score: f32,
    pub visibility: Option<f32>,
}

/// A validated 2D pose from one camera, already mapped to host time.
/// This is what calibration and body fusion consume, regardless of source
/// (local USB camera, phone PWA, future native app).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Pose2DObservation {
    pub camera: CameraKey,
    pub epoch: CameraEpoch,
    pub sequence: u64,
    /// Model id from the model manifest (e.g. "rtmw-l-256x192"), used for per-model bias.
    pub model_id: String,
    pub intrinsics_revision: u32,
    pub image_size: ImageSize,
    /// Best estimate of the instant the frame depicts, in host time.
    pub frame_time: HostTime,
    /// One-sided uncertainty of `frame_time` (clock mapping + timestamp kind), ns.
    pub frame_time_uncertainty_ns: i64,
    pub timestamp_kind: crate::TimestampKind,
    /// Host time the observation became available to the fusion stage.
    pub received_at: HostTime,
    pub joints: Vec<Observation2D>,
    /// Face/hand detail points (may be empty; older sources never send them).
    #[serde(default)]
    pub details: Vec<crate::DetailObservation2D>,
}

impl Pose2DObservation {
    pub fn joint(&self, j: Joint) -> Option<&Observation2D> {
        self.joints.iter().find(|o| o.joint == j)
    }
}

/// Output tracker slots. The numeric app ids are this product's own stable ids and
/// do not imply any body-part assignment on the receiving application's side.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum TrackerRole {
    Hip,
    LeftFoot,
    RightFoot,
    Chest,
    LeftKnee,
    RightKnee,
    LeftElbow,
    RightElbow,
}

impl TrackerRole {
    /// Initial app-internal OSC tracker id (1 = hip, 2 = left foot, 3 = right foot, ...).
    pub fn default_osc_id(self) -> u8 {
        match self {
            TrackerRole::Hip => 1,
            TrackerRole::LeftFoot => 2,
            TrackerRole::RightFoot => 3,
            TrackerRole::Chest => 4,
            TrackerRole::LeftKnee => 5,
            TrackerRole::RightKnee => 6,
            TrackerRole::LeftElbow => 7,
            TrackerRole::RightElbow => 8,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum TrackingQuality {
    Good,
    /// Observation gap > ~100 ms or reduced evidence; short-term prediction in use.
    Degraded,
    /// Observation gap > ~300 ms; must not be presented as normal tracking.
    Lost,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum TrackingMode {
    /// Triangulated from >= 2 calibrated views.
    MultiView,
    /// Single camera + priors; lower accuracy, displayed as such.
    Monocular,
    /// Not directly observed; completed from connected observed joints / VR devices
    /// and learned bone lengths. Lower accuracy.
    Inferred,
    /// No current evidence; holding/predicting.
    Predicted,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct TrackerPose {
    pub role: TrackerRole,
    pub pose: Pose3,
    pub quality: TrackingQuality,
    pub mode: TrackingMode,
    /// Separate quality for rotation (e.g. roll undetermined when foot points are collinear).
    pub rotation_quality: TrackingQuality,
    /// Host time this pose represents.
    pub time: HostTime,
    /// Age of the newest observation that contributed, seconds.
    pub observation_age_s: f32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum VrDevice {
    Head,
    LeftWrist,
    RightWrist,
}

/// Pose of a VR device (HMD origin / controller-derived wrist), converted to the
/// internal frame. These are *not* the same points as the head joint or image wrist.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct VrPoseSample {
    pub device: VrDevice,
    pub pose: Pose3,
    /// Host receive time (the sender's bundle time is not on the host clock).
    pub received_at: HostTime,
}
