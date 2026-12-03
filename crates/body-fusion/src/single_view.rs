//! Independent single-camera detail estimates for display-only lifts.
use crate::{
    Camera, CameraFusionStats, FusionConfig, FusionStats, JointPose, buffer::ObservationBuffer,
    detail::DetailFrame, geometry, hands::Hands, head,
};
use mocap_core::{
    CameraEpoch, CameraKey, CameraModel, HandEstimate, HeadEstimate, HostTime, JOINT_COUNT,
    Pose2DObservation, TrackingQuality,
};

/// Preview-local smoothing/hold state. Never registers cameras with body fusion.
#[derive(Default)]
pub struct SingleViewDetails {
    identity: Option<(CameraKey, CameraEpoch, mocap_core::Intrinsics)>,
    head: Option<(HeadEstimate, HostTime)>,
    hands: Hands,
}

impl SingleViewDetails {
    /// Estimate in `model`'s world, anchoring hands to the supplied lifted wrists.
    /// Callers must keep these assumed-camera results out of calibrated output.
    pub fn update(
        &mut self,
        model: CameraModel,
        observation: &Pose2DObservation,
        joints: &[JointPose; JOINT_COUNT],
        now: HostTime,
    ) -> (Option<HeadEstimate>, [Option<HandEstimate>; 2]) {
        if !geometry::valid_camera(&model) {
            *self = Self::default();
            return (None, [None; 2]);
        }
        let identity = (observation.camera, observation.epoch, model.intrinsics);
        if self.identity != Some(identity) {
            *self = Self::default();
            self.identity = Some(identity);
        }
        // Preview uses host reception time: uncalibrated clocks may be uncertain.
        let at = observation.received_at;
        let config = FusionConfig::default();
        let fresh = (0.0..=0.1).contains(&now.secs_since(at));
        if fresh
            && self.head.is_none_or(|(_, old)| at > old)
            && let Some(mut estimate) = head::estimate_single_view(model, observation, now)
        {
            if let Some((old, time)) = self.head {
                let dt = at.secs_since(time).clamp(0.0, 0.1);
                estimate.rotation = old
                    .rotation
                    .slerp(&estimate.rotation, 1.0 - (-dt / 0.06).exp());
            }
            self.head = Some((estimate, at));
        }
        let head = self.head.and_then(|(mut h, at)| {
            let age = now.secs_since(at);
            if !(0.0..=0.4).contains(&age) {
                return None;
            }
            h.time = now;
            h.observation_age_s = age as f32;
            Some(h)
        });
        if head.is_none() {
            self.head = None;
        }
        let mut details = DetailFrame::default();
        let mut observed = observation.clone();
        observed.frame_time = at;
        observed.frame_time_uncertainty_ns = 0;
        details.update(&observed);
        let camera = Camera {
            key: observation.camera,
            model,
            weight: 1.0,
            buffer: ObservationBuffer::new(config.buffer.clone()),
            joined_at: Some(at.add_secs(-config.camera_ramp_s)),
            needs_validation: false,
            epoch: Some(observation.epoch),
            stats: CameraFusionStats::default(),
            depth_anchor: None,
            details,
        };
        let mut hands =
            self.hands
                .update(&[camera], joints, now, &config, &mut FusionStats::default());
        for h in hands.iter_mut().flatten() {
            h.quality = TrackingQuality::Degraded;
        }
        (head, hands)
    }
}
