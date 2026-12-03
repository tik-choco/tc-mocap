//! Local single-person fusion in metres (+Y up, +Z backward).
//! Calibrations and VR inputs must share a common world frame. No I/O or logging.

mod buffer;
mod completion;
mod detail;
mod geometry;
mod hands;
mod head;
pub mod single_view;
mod skeleton;
mod temporal;

pub use buffer::{BufferConfig, JointEstimate2D, ModelBias, ObservationBuffer};
use mocap_core::{
    CameraEpoch, CameraKey, CameraModel, HostTime, JOINT_COUNT, Joint, Pose2DObservation,
    TrackerPose, TrackingMode, TrackingQuality, Vec3, VrDevice, VrPoseSample,
};
pub use skeleton::{BoneLengths, ContactConfig};
use std::collections::BTreeMap;

/// Thresholds in metres and seconds. Scores are weights, not probabilities.
#[derive(Debug, Clone)]
pub struct FusionConfig {
    pub buffer: BufferConfig,
    pub degraded_after_s: f64,
    pub lost_after_s: f64,
    pub prediction_limit_s: f64,
    pub min_score: f64,
    pub huber_px: f64,
    pub reject_px: f64,
    pub min_ray_angle_rad: f64,
    pub camera_ramp_s: f64,
    pub filter_min_cutoff_hz: f64,
    pub filter_beta: f64,
    pub floor_y: f64,
    pub contact: ContactConfig,
    /// Tracker-local offset from mid-hip; zero by default.
    pub hip_offset: Vec3,
    /// Nose offset from HMD origin in HMD local coordinates.
    pub head_joint_offset: Vec3,
    /// Wrist joint offsets from controller-derived origins in device coordinates.
    pub wrist_joint_offsets: [Vec3; 2],
    pub vr_weight: f64,
    pub vr_max_age_s: f64,
    pub vr_max_residual_m: f64,
    /// Weak initial depth fallback for a single camera.
    pub monocular_depth_m: f64,
    /// Maximum measured-joint hold, seconds (default 0.3, hard cap 0.4).
    pub completion_hold_s: f64,
    /// Continuous supported availability before sending a tracker (default 0.3 s).
    pub tracker_acquire_s: f64,
    /// Reappearance transition time constant (default 0.08 s).
    pub tracker_blend_s: f64,
    /// Maximum translation per reappearance step (default 0.08 m).
    pub tracker_max_step_m: f64,
    /// Maximum reappearance translation speed (default 3 m/s).
    pub tracker_recovery_speed_m_s: f64,
    /// Torso, shoulder width, hip width, upper arm, forearm, thigh, shank
    /// initial priors in metres, used until trustworthy lengths are learned.
    pub completion_lengths_m: [f64; 7],
    /// Accepted measured segment / learned length range (default 0.5..1.6).
    pub completion_length_ratios: [f64; 2],
    /// Relative median deviation allowed to teach a length (default 0.25).
    pub completion_learning_gate: f64,
    /// Endpoint reach tolerance for two-bone IK (default 0.02 m).
    pub completion_ik_slack_m: f64,
}

impl Default for FusionConfig {
    fn default() -> Self {
        Self {
            buffer: BufferConfig::default(),
            degraded_after_s: 0.1,
            lost_after_s: 0.3,
            prediction_limit_s: 0.03,
            min_score: 0.15,
            huber_px: 3.0,
            reject_px: 12.0,
            min_ray_angle_rad: 5.0_f64.to_radians(),
            camera_ramp_s: 0.25,
            filter_min_cutoff_hz: 8.0,
            filter_beta: 0.7,
            floor_y: 0.0,
            contact: ContactConfig::default(),
            hip_offset: Vec3::zeros(),
            head_joint_offset: Vec3::new(0.0, -0.04, -0.10),
            wrist_joint_offsets: [Vec3::zeros(); 2],
            vr_weight: 0.12,
            vr_max_age_s: 0.08,
            vr_max_residual_m: 0.35,
            monocular_depth_m: 2.5,
            completion_hold_s: 0.3,
            tracker_acquire_s: 0.3,
            tracker_blend_s: 0.08,
            tracker_max_step_m: 0.08,
            tracker_recovery_speed_m_s: 3.0,
            completion_lengths_m: [0.48, 0.4, 0.28, 0.3, 0.26, 0.43, 0.43],
            completion_length_ratios: [0.5, 1.6],
            completion_learning_gate: 0.25,
            completion_ik_slack_m: 0.02,
        }
    }
}

/// Lost joints have no position rather than a stale good pose.
#[derive(Debug, Clone, Copy)]
pub struct JointPose {
    pub joint: Joint,
    pub position: Option<Vec3>,
    pub quality: TrackingQuality,
    pub mode: TrackingMode,
    pub observation_time: Option<HostTime>,
    pub reprojection_error_px: f64,
    pub views: u8,
}

/// Aggregate diagnostics, without images, coordinates or identifiers.
/// Rejection/swap counters are cumulative; joint counts and contacts describe this step.
#[derive(Debug, Default, Clone, Copy)]
pub struct FusionStats {
    /// Current head evidence; absent when the bounded hold expired.
    pub head_source: Option<mocap_core::HeadSource>,
    pub hand_points: [u8; 2],
    /// Pre-anchor wrist disagreement in metres (zero when unavailable).
    pub hand_wrist_residual_m: [f64; 2],
    pub hand_swapped_views: u64,
    pub rejected_observations: u64,
    pub swapped_frames: u64,
    pub rejected_views: u64,
    pub vr_inconsistencies: u64,
    pub triangulated_joints: u32,
    pub monocular_joints: u32,
    pub contacts: [bool; 2],
    /// Current completed-joint counts; inference/holds never count as measurements.
    pub measured_multiview_joints: u32,
    pub measured_monocular_joints: u32,
    pub inferred_joints: u32,
    pub held_joints: u32,
    pub rejected_bone_measurements: u64,
    /// Torso, left arm, right arm, left leg, right leg, in that order.
    pub coverage: [RegionCoverage; 5],
}

/// Evidence coverage, without coordinates; views is the weakest measured joint.
#[derive(Debug, Default, Clone, Copy)]
pub struct RegionCoverage {
    pub multiview: u8,
    pub monocular: u8,
    pub inferred: u8,
    pub held: u8,
    pub lost: u8,
    pub views: u8,
}

/// Cumulative per-camera joint-view counters, without observations or coordinates.
#[derive(Debug, Default, Clone, Copy, serde::Serialize, serde::Deserialize)]
pub struct CameraFusionStats {
    pub accepted_frames: u64,
    pub rejected_frames: u64,
    pub swapped_frames: u64,
    pub unavailable_estimates: u64,
    pub score_rejections: u64,
    pub validation_rejections: u64,
    pub selected_views: u64,
    pub consensus_rejections: u64,
    pub contributed_views: u64,
}

/// Eight tracker slots and semantic joints at the requested host time.
#[derive(Debug, Clone)]
pub struct FusionOutput {
    pub trackers: Vec<TrackerPose>,
    pub joints: [JointPose; JOINT_COUNT],
    /// Head orientation (VR > face details > body joints); `None` when unknown.
    pub head: Option<mocap_core::HeadEstimate>,
    /// Hand keypoints indexed by [`mocap_core::HandSide::index`]; `None` when unknown.
    pub hands: [Option<mocap_core::HandEstimate>; 2],
    pub stats: FusionStats,
}

impl Default for FusionOutput {
    fn default() -> Self {
        Self {
            trackers: Vec::with_capacity(8),
            joints: std::array::from_fn(|i| JointPose {
                joint: Joint::ALL[i],
                position: None,
                quality: TrackingQuality::Lost,
                mode: TrackingMode::Predicted,
                observation_time: None,
                reprojection_error_px: 0.0,
                views: 0,
            }),
            head: None,
            hands: [None, None],
            stats: FusionStats::default(),
        }
    }
}

struct Camera {
    key: CameraKey,
    model: CameraModel,
    weight: f64,
    buffer: ObservationBuffer,
    joined_at: Option<HostTime>,
    needs_validation: bool,
    epoch: Option<CameraEpoch>,
    stats: CameraFusionStats,
    depth_anchor: Option<Vec3>,
    details: detail::DetailFrame,
}

/// Fusion state; joining/leaving cameras preserve other histories and joint filters.
pub struct BodyFusion {
    head: head::Head,
    hands: hands::Hands,
    config: FusionConfig,
    cameras: Vec<Camera>,
    biases: BTreeMap<String, ModelBias>,
    filters: [temporal::JointFilter; JOINT_COUNT],
    vr: [Option<VrPoseSample>; 3],
    skeleton: skeleton::Skeleton,
    completion: completion::Completion,
    tracker_gate: completion::TrackerGate,
    candidates: Vec<geometry::View>,
    stats: FusionStats,
    last_step: Option<HostTime>,
}

impl BodyFusion {
    /// Construct an empty engine; invalid numeric settings use safe defaults.
    pub fn new(mut config: FusionConfig) -> Self {
        let defaults = FusionConfig::default();
        macro_rules! positive { ($($field:ident),*) => {$(
            if !config.$field.is_finite() || config.$field <= 0.0 { config.$field = defaults.$field; }
        )*}; }
        positive!(
            degraded_after_s,
            lost_after_s,
            prediction_limit_s,
            huber_px,
            reject_px,
            min_ray_angle_rad,
            camera_ramp_s,
            filter_min_cutoff_hz,
            vr_max_age_s,
            vr_max_residual_m,
            monocular_depth_m
        );
        config.lost_after_s = config.lost_after_s.max(config.degraded_after_s);
        config.prediction_limit_s = config.prediction_limit_s.min(0.03);
        config.reject_px = config.reject_px.max(config.huber_px);
        config.min_score = finite_clamp(config.min_score, 0.0, 1.0, defaults.min_score);
        config.filter_beta = finite_clamp(config.filter_beta, 0.0, 100.0, defaults.filter_beta);
        config.vr_weight = finite_clamp(config.vr_weight, 0.0, 0.5, defaults.vr_weight);
        config.completion_hold_s = finite_clamp(
            config.completion_hold_s,
            0.01,
            0.4,
            defaults.completion_hold_s,
        );
        config.tracker_acquire_s = finite_clamp(
            config.tracker_acquire_s,
            0.3,
            2.0,
            defaults.tracker_acquire_s,
        );
        config.tracker_blend_s =
            finite_clamp(config.tracker_blend_s, 0.001, 0.5, defaults.tracker_blend_s);
        config.tracker_max_step_m = finite_clamp(
            config.tracker_max_step_m,
            0.001,
            0.5,
            defaults.tracker_max_step_m,
        );
        config.tracker_recovery_speed_m_s = finite_clamp(
            config.tracker_recovery_speed_m_s,
            0.01,
            20.0,
            defaults.tracker_recovery_speed_m_s,
        );
        for (i, length) in config.completion_lengths_m.iter_mut().enumerate() {
            *length = finite_clamp(*length, 0.05, 1.0, defaults.completion_lengths_m[i]);
        }
        config.completion_length_ratios[0] =
            finite_clamp(config.completion_length_ratios[0], 0.1, 0.9, 0.5);
        config.completion_length_ratios[1] =
            finite_clamp(config.completion_length_ratios[1], 1.1, 3.0, 1.6);
        config.completion_learning_gate = finite_clamp(
            config.completion_learning_gate,
            0.01,
            0.5,
            defaults.completion_learning_gate,
        );
        config.completion_ik_slack_m = finite_clamp(
            config.completion_ik_slack_m,
            0.0,
            0.1,
            defaults.completion_ik_slack_m,
        );
        if !config.floor_y.is_finite() {
            config.floor_y = 0.0;
        }
        for offset in [&mut config.hip_offset, &mut config.head_joint_offset] {
            if !offset.iter().all(|v| v.is_finite()) {
                *offset = Vec3::zeros();
            }
        }
        for offset in &mut config.wrist_joint_offsets {
            if !offset.iter().all(|v| v.is_finite()) {
                *offset = Vec3::zeros();
            }
        }
        Self {
            head: head::Head::default(),
            hands: hands::Hands::default(),
            config,
            cameras: Vec::new(),
            biases: BTreeMap::new(),
            filters: std::array::from_fn(|_| temporal::JointFilter::default()),
            vr: [None; 3],
            skeleton: skeleton::Skeleton::default(),
            completion: completion::Completion::default(),
            tracker_gate: completion::TrackerGate::default(),
            candidates: Vec::new(),
            stats: FusionStats::default(),
            last_step: None,
        }
    }

    /// Add/recalibrate a camera; invalid calibration or weight returns false.
    /// Recalibration clears only this camera's history and ramps its contribution.
    pub fn set_camera(&mut self, key: CameraKey, model: CameraModel, weight: f64) -> bool {
        if !geometry::valid_camera(&model) || !weight.is_finite() || weight <= 0.0 {
            return false;
        }
        self.hands.invalidate();
        if let Some(c) = self.cameras.iter_mut().find(|c| c.key == key) {
            c.buffer = ObservationBuffer::new(self.config.buffer.clone());
            c.joined_at = None;
            c.needs_validation = self.last_step.is_some();
            c.epoch = None;
            c.depth_anchor = None;
            c.details = detail::DetailFrame::default();
            c.model = model;
            c.weight = weight.min(100.0);
        } else {
            self.cameras.push(Camera {
                key,
                model,
                weight: weight.min(100.0),
                buffer: ObservationBuffer::new(self.config.buffer.clone()),
                joined_at: None,
                needs_validation: self.last_step.is_some(),
                epoch: None,
                stats: CameraFusionStats::default(),
                depth_anchor: None,
                details: detail::DetailFrame::default(),
            });
            // Reserve outside the hot path. reserve() is relative to current length.
            self.candidates.reserve(self.cameras.len());
        }
        true
    }

    /// Bind calibration to an explicit camera epoch before accepting any observations.
    /// `set_camera` otherwise binds to the first accepted epoch; changes require revalidation.
    pub fn set_camera_epoch(
        &mut self,
        key: CameraKey,
        model: CameraModel,
        weight: f64,
        epoch: CameraEpoch,
    ) -> bool {
        if !self.set_camera(key, model, weight) {
            return false;
        }
        if let Some(c) = self.cameras.iter_mut().find(|c| c.key == key) {
            c.epoch = Some(epoch);
        }
        true
    }

    /// Remove one camera, preserving the skeleton and other histories.
    pub fn remove_camera(&mut self, key: CameraKey) {
        self.cameras.retain(|c| c.key != key);
        self.hands.invalidate();
    }

    /// Update participation without clearing history; zero suspends contribution.
    pub fn set_camera_weight(&mut self, key: CameraKey, weight: f64) -> bool {
        if !weight.is_finite() || weight < 0.0 {
            return false;
        }
        let Some(camera) = self.cameras.iter_mut().find(|c| c.key == key) else {
            return false;
        };
        let weight = weight.min(100.0);
        if camera.weight != weight {
            camera.weight = weight;
            self.hands.invalidate();
        }
        true
    }

    /// Read one installed camera's counters; recalibration preserves its counters.
    pub fn camera_stats(&self, key: CameraKey) -> Option<CameraFusionStats> {
        self.cameras.iter().find(|c| c.key == key).map(|c| c.stats)
    }

    /// Set a model's pixel bias and score calibration for subsequent observations.
    pub fn set_model_bias(&mut self, model_id: String, bias: ModelBias) {
        self.biases.insert(model_id, bias.sanitized());
    }

    /// Accept a calibrated observation; stale epochs and invalid geometry are rejected.
    pub fn push_observation(&mut self, obs: Pose2DObservation) -> bool {
        let Some(c) = self.cameras.iter_mut().find(|c| c.key == obs.camera) else {
            self.stats.rejected_observations += 1;
            return false;
        };
        if obs.intrinsics_revision != c.model.intrinsics.revision
            || obs.image_size != c.model.intrinsics.size
            || obs.frame_time_uncertainty_ns < 0
            || c.epoch.is_some_and(|epoch| epoch != obs.epoch)
        {
            self.stats.rejected_observations += 1;
            c.stats.rejected_frames += 1;
            return false;
        }
        let bias = self.biases.get(&obs.model_id).copied().unwrap_or_default();
        let mut frame = buffer::BufferedFrame::from_observation(&obs, &bias);
        let swapped = skeleton::fix_leg_swap(&mut frame, &c.model, &self.filters, &self.config);
        let accepted = c.buffer.push_frame(frame);
        if accepted {
            c.details.update(&obs);
            c.joined_at.get_or_insert(obs.frame_time);
            c.epoch.get_or_insert(obs.epoch);
            self.stats.swapped_frames += u64::from(swapped);
            c.stats.accepted_frames += 1;
            c.stats.swapped_frames += u64::from(swapped);
        } else {
            self.stats.rejected_observations += 1;
            c.stats.rejected_frames += 1;
        }
        accepted
    }

    /// Cache finite, monotonic VR inputs as optional soft constraints.
    pub fn push_vr(&mut self, sample: VrPoseSample) -> bool {
        if !sample.pose.position.iter().all(|v| v.is_finite())
            || !sample.pose.rotation.coords.iter().all(|v| v.is_finite())
        {
            return false;
        }
        let index = match sample.device {
            VrDevice::Head => 0,
            VrDevice::LeftWrist => 1,
            VrDevice::RightWrist => 2,
        };
        if self.vr[index].is_some_and(|old| old.received_at > sample.received_at) {
            return false;
        }
        self.vr[index] = Some(sample);
        true
    }

    /// Fuse at host time. Allocates an owned tracker Vec; `step_into` reuses storage.
    pub fn step(&mut self, time: HostTime) -> FusionOutput {
        let mut output = FusionOutput::default();
        self.step_into(time, &mut output);
        output
    }

    /// Reuse output storage; no hot-path allocation after camera setup and output reserve.
    /// Backwards output times are clamped to the previous step.
    pub fn step_into(&mut self, time: HostTime, output: &mut FusionOutput) {
        let time = self.last_step.map_or(time, |last| time.max(last));
        self.stats.triangulated_joints = 0;
        self.stats.monocular_joints = 0;
        for camera in &mut self.cameras {
            if camera.depth_anchor.is_none() {
                camera.depth_anchor = initial_depth_anchor(camera, time, &self.vr, &self.config);
            }
        }
        for joint in Joint::ALL {
            let index = joint.index();
            let filter = &mut self.filters[index];
            self.candidates.clear();
            for (camera_index, c) in self.cameras.iter_mut().enumerate() {
                if c.weight <= 0.0 {
                    continue;
                }
                let Some(estimate) =
                    c.buffer
                        .estimate(time, joint, filter.speed_at(time, &self.config))
                else {
                    c.stats.unavailable_estimates += 1;
                    continue;
                };
                if estimate.score < self.config.min_score {
                    c.stats.score_rejections += 1;
                    continue;
                }
                let ramp = c.joined_at.map_or(0.05, |at| {
                    (buffer::seconds(time, at) / self.config.camera_ramp_s).clamp(0.05, 1.0)
                });
                let mut view = geometry::View::new(c.model, estimate, c.weight * ramp);
                view.camera_index = camera_index;
                if !view.is_valid() {
                    continue;
                }
                if c.needs_validation
                    && let Some(prior) = filter.multiview_prior(time, &self.config)
                    && geometry::residual(&view, prior) > self.config.reject_px * 2.0
                {
                    self.stats.rejected_views += 1;
                    c.stats.validation_rejections += 1;
                    continue;
                }
                self.candidates.push(view);
            }
            let selected = geometry::select_views(&self.candidates);
            let mut measurement = geometry::triangulate(&selected, &self.config);
            for (slot, view) in selected.iter().enumerate() {
                if let Some(view) = view {
                    let stats = &mut self.cameras[view.camera_index].stats;
                    stats.selected_views += 1;
                    if selected[1].is_some() {
                        if measurement.is_some_and(|m| m.inliers[slot]) {
                            stats.contributed_views += 1;
                        } else {
                            stats.consensus_rejections += 1;
                        }
                    } else {
                        stats.contributed_views += 1;
                    }
                }
            }
            if measurement.is_none()
                && selected[1].is_none()
                && let Some(view) = selected[0]
            {
                let prior = filter
                    .predict(view.estimate.observation_time, &self.config)
                    .or_else(|| self.skeleton.depth_prior(joint, &output.joints))
                    .or_else(|| {
                        if filter.is_empty()
                            && is_sole_joint(joint)
                            && self.cameras[view.camera_index].depth_anchor.is_some()
                        {
                            floor_intersection(view.center, view.ray, self.config.floor_y)
                        } else {
                            None
                        }
                    })
                    .or(self.cameras[view.camera_index].depth_anchor);
                let depth = prior.map_or(self.config.monocular_depth_m, |p| {
                    // Preserve a camera-facing depth plane, rather than repeatedly
                    // projecting the prior onto a noisy ray and shrinking its depth.
                    let forward = view.camera.extrinsics.rotation.inverse() * Vec3::z();
                    let axis = Vec3::new(forward.x, 0.0, forward.z)
                        .try_normalize(1e-6)
                        .unwrap_or(forward);
                    let denominator = view.ray.dot(&axis);
                    if denominator > 0.05 {
                        ((p - view.center).dot(&axis) / denominator).clamp(0.2, 20.0)
                    } else {
                        self.config.monocular_depth_m
                    }
                });
                measurement = Some(geometry::Measurement {
                    position: view.center + view.ray * depth,
                    time: view.estimate.observation_time,
                    quality: TrackingQuality::Degraded,
                    mode: TrackingMode::Monocular,
                    error_px: 0.0,
                    views: 1,
                    rejected: 0,
                    inliers: [true, false, false, false],
                });
            }
            if let Some(mut m) = measurement {
                self.stats.rejected_views += u64::from(m.rejected);
                match m.mode {
                    TrackingMode::MultiView => self.stats.triangulated_joints += 1,
                    TrackingMode::Monocular => self.stats.monocular_joints += 1,
                    TrackingMode::Predicted | TrackingMode::Inferred => {}
                }
                apply_vr(joint, &mut m, &self.vr, &self.config, &mut self.stats);
                filter.update(m, &self.config);
            }
            output.joints[index] = filter.output(joint, time, &self.config);
        }
        let evidence =
            std::array::from_fn(|i| self.filters[i].observation(Joint::ALL[i], time, &self.config));
        self.skeleton
            .constrain(&mut output.joints, &evidence, time, &self.config);
        self.completion.complete(
            &mut output.joints,
            &evidence,
            &self.vr,
            time,
            &self.config,
            &mut self.stats,
        );
        self.skeleton
            .trackers(&output.joints, time, &self.config, &mut output.trackers);
        self.tracker_gate
            .apply(&mut output.trackers, time, &self.config);
        completion::coverage(&output.joints, &mut self.stats);
        self.stats.contacts = self.skeleton.contacts();
        output.head = self
            .head
            .update(&self.cameras, &output.joints, &self.vr, time, &self.config);
        output.hands = self.hands.update(
            &self.cameras,
            &output.joints,
            time,
            &self.config,
            &mut self.stats,
        );
        self.stats.head_source = output.head.map(|head| head.source);
        output.stats = self.stats;
        self.last_step = Some(time);
    }

    /// Robust running left/right thigh, shank and foot lengths in metres.
    pub fn bone_lengths(&self) -> BoneLengths {
        self.skeleton.lengths()
    }
}

fn finite_clamp(value: f64, lo: f64, hi: f64, fallback: f64) -> f64 {
    if value.is_finite() {
        value.clamp(lo, hi)
    } else {
        fallback
    }
}

// Initial depth only: a fresh HMD anchor, or an assumed standing sole on the
// calibrated floor. Subsequent motion is never projected onto the floor.
fn initial_depth_anchor(
    camera: &Camera,
    time: HostTime,
    vr: &[Option<VrPoseSample>; 3],
    config: &FusionConfig,
) -> Option<Vec3> {
    initial_floor_anchor(camera, time, config).or_else(|| {
        // A nose point is not a pelvis depth plane. Prefer visible floor support
        // for body initialization; HMD is a weaker fallback when feet are hidden.
        let head = vr[0]
            .filter(|head| buffer::seconds(time, head.received_at).abs() <= config.vr_max_age_s)?;
        Some(head.pose.position + head.pose.rotation * config.head_joint_offset)
    })
}

fn initial_floor_anchor(camera: &Camera, time: HostTime, config: &FusionConfig) -> Option<Vec3> {
    let center = camera.model.extrinsics.center().coords;
    let floor_point = |joint| {
        let estimate = camera.buffer.estimate(time, joint, 0.0)?;
        if estimate.score < config.min_score {
            return None;
        }
        let ray = camera
            .model
            .pixel_ray_world(estimate.pixel.x, estimate.pixel.y);
        if ray.y >= -0.05 {
            return None;
        }
        floor_intersection(center, ray, config.floor_y)
    };
    let mut supports = Vec3::zeros();
    for ids in [
        [
            Joint::LeftHeel,
            Joint::LeftBigToe,
            Joint::LeftSmallToe,
            Joint::LeftFootTip,
        ],
        [
            Joint::RightHeel,
            Joint::RightBigToe,
            Joint::RightSmallToe,
            Joint::RightFootTip,
        ],
    ] {
        let heel = floor_point(ids[0])?;
        let mut toes = Vec3::zeros();
        let mut count = 0;
        for joint in &ids[1..] {
            if let Some(point) = floor_point(*joint) {
                toes += point;
                count += 1;
            }
        }
        if count == 0 {
            return None;
        }
        supports += (heel + toes / f64::from(count)) * 0.5;
    }
    Some(supports * 0.5)
}

fn is_sole_joint(joint: Joint) -> bool {
    matches!(
        joint,
        Joint::LeftHeel
            | Joint::RightHeel
            | Joint::LeftBigToe
            | Joint::RightBigToe
            | Joint::LeftSmallToe
            | Joint::RightSmallToe
            | Joint::LeftFootTip
            | Joint::RightFootTip
    )
}

fn floor_intersection(center: Vec3, ray: Vec3, floor_y: f64) -> Option<Vec3> {
    if ray.y >= -0.05 {
        return None;
    }
    let depth = (floor_y - center.y) / ray.y;
    (0.2..=20.0)
        .contains(&depth)
        .then_some(center + ray * depth)
}

fn apply_vr(
    joint: Joint,
    m: &mut geometry::Measurement,
    vr: &[Option<VrPoseSample>; 3],
    config: &FusionConfig,
    stats: &mut FusionStats,
) {
    let (i, offset) = match joint {
        Joint::Nose => (0, config.head_joint_offset),
        Joint::LeftWrist => (1, config.wrist_joint_offsets[0]),
        Joint::RightWrist => (2, config.wrist_joint_offsets[1]),
        _ => return,
    };
    let Some(sample) = vr[i] else {
        return;
    };
    if buffer::seconds(m.time, sample.received_at).abs() > config.vr_max_age_s {
        return;
    }
    let target = sample.pose.position + sample.pose.rotation * offset;
    if (m.position - target).norm() > config.vr_max_residual_m {
        stats.vr_inconsistencies += 1;
        return;
    }
    m.position += (target - m.position) * config.vr_weight;
}

#[cfg(test)]
mod tests;
