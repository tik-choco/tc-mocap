use crate::{HostTime, TrackerPose, VrDevice, VrPoseSample};

/// Source of VR head/wrist poses (OSC receiver, replay, synthetic).
pub trait VrPoseSource: Send {
    /// Latest sample for a device, if any has been received.
    fn latest(&self, device: VrDevice) -> Option<VrPoseSample>;
}

/// Destination of fused tracker poses (OSC sender, recorder in tests).
/// Must not block for long: called from the output loop.
pub trait TrackerSink: Send {
    type Error: std::error::Error + Send + Sync + 'static;
    /// `poses` were all generated for the same output time `t`.
    fn send(&mut self, t: HostTime, poses: &[TrackerPose]) -> Result<(), Self::Error>;
}
