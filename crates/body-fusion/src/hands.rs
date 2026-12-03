//! Observation-timed articulated hands. No image storage or step allocations.
#[path = "hand_fit.rs"]
mod fit;
#[cfg(test)]
mod tests {
    use super::*;
    use crate::{BodyFusion, FusionOutput};
    use mocap_core::{
        CameraEpoch, CameraModel, DetailObservation2D, DetailPoint, DeviceId, Distortion,
        Extrinsics, ImageSize, Intrinsics, Pose2DObservation, Quat, TimestampKind,
    };

    fn model(index: usize) -> CameraModel {
        let center = Vec3::new([-0.8, 0.8, -0.2, 0.5][index], 0.0, 0.0);
        CameraModel {
            intrinsics: Intrinsics {
                size: ImageSize {
                    width: 1280,
                    height: 960,
                },
                fx: 900.0,
                fy: 900.0,
                cx: 640.0,
                cy: 480.0,
                distortion: Distortion::default(),
                revision: 1,
            },
            extrinsics: Extrinsics {
                rotation: Quat::identity(),
                translation: -center,
            },
        }
    }
    fn body() -> [JointPose; JOINT_COUNT] {
        let mut joints = FusionOutput::default().joints;
        for side in 0..2 {
            let anchor = Vec3::new(if side == 0 { -0.25 } else { 0.25 }, 0.7, 3.0);
            for (joint, p) in [
                (wrist(side), anchor),
                (elbow(side), anchor - Vec3::y() * 0.26),
            ] {
                joints[joint.index()].position = Some(p);
                joints[joint.index()].quality = TrackingQuality::Good;
                joints[joint.index()].mode = TrackingMode::MultiView;
                joints[joint.index()].observation_time = Some(HostTime::from_secs_f64(1.0));
            }
        }
        joints
    }
    fn hand(anchor: Vec3) -> [Vec3; HAND_POINT_COUNT] {
        let mut points = [anchor; HAND_POINT_COUNT];
        for finger in 0..5 {
            let root = 1 + 4 * finger;
            let direction = Vec3::new([-0.8, -0.35, 0.0, 0.35, 0.65][finger], 1.0, 0.0).normalize();
            points[root] = anchor + direction * (RATIOS[root] * 0.26);
            for point in root + 1..root + 4 {
                points[point] = points[point - 1] + Vec3::y() * RATIOS[point] * 0.26;
            }
        }
        points
    }
    fn fixture(
        n: usize,
        offset: Vec3,
        swap: Option<usize>,
        outlier: Option<usize>,
    ) -> (BodyFusion, [JointPose; JOINT_COUNT]) {
        let joints = body();
        let mut engine = BodyFusion::new(FusionConfig::default());
        for i in 0..n {
            let key = CameraKey {
                device: DeviceId::LOCAL,
                index: i as u32,
            };
            assert!(engine.set_camera(key, model(i), 1.0));
            let mut details = Vec::new();
            for side in 0..2 {
                let points = hand(joints[wrist(side).index()].position.expect("fixture") + offset);
                for (point, position) in points.into_iter().enumerate() {
                    let mut p = model(i)
                        .project(&Point3::from(position))
                        .expect("fixture projection");
                    if outlier == Some(i) && point == 8 {
                        p.x += 80.0;
                        p.y -= 60.0;
                    }
                    details.push(DetailObservation2D {
                        point: DetailPoint::hand(
                            HandSide::BOTH[if swap == Some(i) { 1 - side } else { side }],
                            point,
                        )
                        .expect("fixture id"),
                        u: p.x as f32,
                        v: p.y as f32,
                        score: 0.95,
                    });
                }
            }
            assert!(engine.push_observation(Pose2DObservation {
                camera: key,
                epoch: CameraEpoch(1),
                sequence: 1,
                model_id: "test".into(),
                intrinsics_revision: 1,
                image_size: model(i).intrinsics.size,
                frame_time: HostTime::from_secs_f64(1.0),
                frame_time_uncertainty_ns: 500_000,
                timestamp_kind: TimestampKind::Sensor,
                received_at: HostTime::from_secs_f64(1.01),
                joints: Vec::new(),
                details,
            }));
        }
        (engine, joints)
    }

    #[test]
    fn multiview_rejects_outlier_fixes_side_and_anchors_body_wrist() {
        let offset = Vec3::new(0.01, -0.015, 0.0);
        let (engine, joints) = fixture(4, offset, Some(2), Some(3));
        let mut hands = Hands::default();
        let mut stats = FusionStats::default();
        let time = HostTime::from_secs_f64(1.02);
        let output = hands.update(&engine.cameras, &joints, time, &engine.config, &mut stats);
        let (clean, _) = fixture(4, offset, None, None);
        let clean_output = Hands::default().update(
            &clean.cameras,
            &joints,
            time,
            &clean.config,
            &mut FusionStats::default(),
        );
        for side in 0..2 {
            let estimate = output[side].expect("hand");
            let anchor = joints[wrist(side).index()].position.expect("wrist");
            assert_eq!(estimate.points[0], Some(anchor));
            for (actual, expected) in estimate
                .points
                .iter()
                .zip(clean_output[side].expect("clean").points)
            {
                assert!((actual.expect("point") - expected.expect("clean point")).norm() < 0.007);
            }
            assert_eq!(estimate.mode, TrackingMode::MultiView);
            assert_eq!(stats.hand_points[side], 21);
            assert!((stats.hand_wrist_residual_m[side] - offset.norm()).abs() < 1e-5);
        }
        assert_eq!(stats.hand_swapped_views, 1);
        hands.update(&engine.cameras, &joints, time, &engine.config, &mut stats);
        assert_eq!(stats.hand_swapped_views, 1);
    }

    #[test]
    fn monocular_is_bounded_anchored_and_degraded() {
        let (engine, joints) = fixture(1, Vec3::zeros(), None, None);
        let output = Hands::default().update(
            &engine.cameras,
            &joints,
            HostTime::from_secs_f64(1.0),
            &engine.config,
            &mut FusionStats::default(),
        );
        let estimate = output[0].expect("hand");
        assert_eq!(estimate.mode, TrackingMode::Monocular);
        assert_eq!(estimate.quality, TrackingQuality::Degraded);
        assert_eq!(
            estimate.points[0],
            joints[Joint::LeftWrist.index()].position
        );
        for point in 1..HAND_POINT_COUNT {
            let p = estimate.points[point].expect("point");
            let parent = estimate.points[PARENT[point]].expect("parent");
            assert!(((p - parent).norm() - RATIOS[point] * 0.26).abs() < 1e-8);
        }
    }

    #[test]
    fn missing_fingers_expire_from_their_own_observation_time() {
        let (mut engine, joints) = fixture(2, Vec3::zeros(), None, None);
        engine.config.completion_hold_s = 0.4;
        let mut hands = Hands::default();
        let mut stats = FusionStats::default();
        hands.update(
            &engine.cameras,
            &joints,
            HostTime::from_secs_f64(1.0),
            &engine.config,
            &mut stats,
        );
        hands.update(
            &engine.cameras,
            &joints,
            HostTime::from_secs_f64(1.07),
            &engine.config,
            &mut stats,
        );
        for camera in &mut engine.cameras {
            camera.details.points[5..9].fill(None);
            camera.details.time = Some(HostTime::from_secs_f64(1.2));
        }
        let output = hands.update(
            &engine.cameras,
            &joints,
            HostTime::from_secs_f64(1.2),
            &engine.config,
            &mut stats,
        );
        assert!(output[0].expect("partial hand").points[8].is_some());
        for camera in &mut engine.cameras {
            camera.details.time = Some(HostTime::from_secs_f64(1.41));
        }
        let output = hands.update(
            &engine.cameras,
            &joints,
            HostTime::from_secs_f64(1.41),
            &engine.config,
            &mut stats,
        );
        let hand = output[0].expect("partial hand");
        assert!(hand.points[8].is_none());
        assert!(hand.points[7].is_none());
        assert!(hand.points[11].is_some());
        assert_eq!(stats.hand_points[0], 17);
    }

    #[test]
    fn palm_only_never_invents_fingers_and_two_distinct_points_are_required() {
        let (mut engine, joints) = fixture(2, Vec3::zeros(), None, None);
        for camera in &mut engine.cameras {
            for side in 0..2 {
                for point in 0..HAND_POINT_COUNT {
                    if ![0, 1, 5, 9, 13, 17].contains(&point) {
                        camera.details.points[side * HAND_POINT_COUNT + point] = None;
                    }
                }
            }
        }
        let mut hands = Hands::default();
        let out = hands.update(
            &engine.cameras,
            &joints,
            HostTime::from_secs_f64(1.0),
            &engine.config,
            &mut FusionStats::default(),
        );
        for hand in out.into_iter().flatten() {
            assert_eq!(hand.points.iter().flatten().count(), 6);
            assert!(hand.points[8].is_none());
        }
    }

    #[test]
    fn cached_frames_do_not_refit_and_holds_expire_without_new_observations() {
        let (engine, mut joints) = fixture(2, Vec3::zeros(), None, None);
        let mut hands = Hands::default();
        let mut stats = FusionStats::default();
        let first = hands.update(
            &engine.cameras,
            &joints,
            HostTime::from_secs_f64(1.0),
            &engine.config,
            &mut stats,
        );
        let angles = hands.sides[0].fit.angles;
        let movement = Vec3::new(0.01, 0.0, 0.0);
        joints[Joint::LeftWrist.index()].position = joints[Joint::LeftWrist.index()]
            .position
            .map(|p| p + movement);
        let second = hands.update(
            &engine.cameras,
            &joints,
            HostTime::from_secs_f64(1.01),
            &engine.config,
            &mut stats,
        );
        assert_eq!(angles, hands.sides[0].fit.angles);
        assert!(
            (second[0].expect("hand").points[8].expect("tip")
                - first[0].expect("hand").points[8].expect("tip")
                - movement)
                .norm()
                < 1e-10
        );
        let expired = hands.update(
            &engine.cameras,
            &joints,
            HostTime::from_secs_f64(1.41),
            &engine.config,
            &mut stats,
        );
        assert!(expired.iter().all(Option::is_none));
    }

    #[test]
    fn stale_future_uncertain_and_disabled_views_never_create_measurements() {
        for kind in 0..5 {
            let (mut engine, joints) = fixture(1, Vec3::zeros(), None, None);
            let camera = &mut engine.cameras[0];
            match kind {
                0 => camera.weight = 0.0,
                1 => camera.details.time = Some(HostTime::from_secs_f64(0.8)),
                2 => camera.details.time = Some(HostTime::from_secs_f64(1.1)),
                3 => camera.details.uncertainty_s = 0.031,
                _ => camera
                    .details
                    .points
                    .iter_mut()
                    .flatten()
                    .for_each(|p| p.u = f32::NAN),
            }
            let output = Hands::default().update(
                &engine.cameras,
                &joints,
                HostTime::from_secs_f64(1.0),
                &engine.config,
                &mut FusionStats::default(),
            );
            assert!(output.iter().all(Option::is_none));
        }
    }

    #[test]
    fn multiview_details_survive_missing_body_wrists() {
        let (engine, mut joints) = fixture(2, Vec3::zeros(), None, None);
        for side in 0..2 {
            let pose = &mut joints[wrist(side).index()];
            pose.position = None;
            pose.quality = TrackingQuality::Lost;
            pose.observation_time = None;
        }
        let mut hands = Hands::default();
        let output = hands.update(
            &engine.cameras,
            &joints,
            HostTime::from_secs_f64(1.0),
            &engine.config,
            &mut FusionStats::default(),
        );
        for estimate in output {
            let hand = estimate.expect("independent detail hand");
            assert_eq!(hand.mode, TrackingMode::MultiView);
            assert_eq!(hand.points.iter().flatten().count(), 21);
        }
        let output = hands.update(
            &engine.cameras,
            &joints,
            HostTime::from_secs_f64(1.5),
            &engine.config,
            &mut FusionStats::default(),
        );
        assert!(output.iter().all(Option::is_none));
    }

    #[test]
    fn bone_learning_uses_distinct_times_and_rejects_outliers() {
        let mut length = Length::default();
        for frame in 0..5 {
            length.teach(0.045, 0.04, HostTime(frame));
        }
        assert!((length.value(0.04) - 0.045).abs() < 1e-10);
        assert!(!length.teach(0.03, 0.04, HostTime(4))); // duplicate time
        assert_eq!(length.count, 5);
        length.teach(f64::NAN, 0.04, HostTime(5));
        length.teach(0.12, 0.04, HostTime(5));
        assert_eq!(length.count, 5);
        assert!((length.value(0.04) - 0.045).abs() < 1e-10);
    }

    #[test]
    fn coincident_views_never_claim_good_multiview_geometry() {
        let (mut engine, joints) = fixture(2, Vec3::zeros(), None, None);
        engine.cameras[1].model = engine.cameras[0].model;
        engine.cameras[1].details.points = engine.cameras[0].details.points;
        let output = Hands::default().update(
            &engine.cameras,
            &joints,
            HostTime::from_secs_f64(1.0),
            &engine.config,
            &mut FusionStats::default(),
        );
        for hand in output.into_iter().flatten() {
            assert_eq!(hand.quality, TrackingQuality::Degraded);
            assert_ne!(hand.mode, TrackingMode::MultiView);
        }
    }

    #[test]
    fn repeated_camera_weight_does_not_refit_cached_observations() {
        let (mut engine, joints) = fixture(2, Vec3::zeros(), None, None);
        let time = HostTime::from_secs_f64(1.0);
        engine.hands.update(
            &engine.cameras,
            &joints,
            time,
            &engine.config,
            &mut FusionStats::default(),
        );
        let before = engine.hands.sides[0].fit.angles;
        let key = engine.cameras[0].key;
        assert!(engine.set_camera_weight(key, 1.0));
        engine.hands.update(
            &engine.cameras,
            &joints,
            time,
            &engine.config,
            &mut FusionStats::default(),
        );
        assert_eq!(before, engine.hands.sides[0].fit.angles);
        assert!(engine.set_camera_weight(key, 0.1));
        engine.hands.update(
            &engine.cameras,
            &joints,
            time,
            &engine.config,
            &mut FusionStats::default(),
        );
        assert_ne!(before, engine.hands.sides[0].fit.angles);
    }

    #[test]
    fn missing_wrist_preserves_alignment_and_detached_hand_only_holds() {
        let (mut engine, joints) = fixture(2, Vec3::new(0.01, 0.01, 0.0), None, None);
        let mut hands = Hands::default();
        hands.update(
            &engine.cameras,
            &joints,
            HostTime::from_secs_f64(1.0),
            &engine.config,
            &mut FusionStats::default(),
        );
        let correction = hands.sides[0].correction;
        for camera in &mut engine.cameras {
            camera.details.points[0] = None;
            camera.details.time = Some(HostTime::from_secs_f64(1.03));
        }
        hands.update(
            &engine.cameras,
            &joints,
            HostTime::from_secs_f64(1.03),
            &engine.config,
            &mut FusionStats::default(),
        );
        assert_eq!(correction, hands.sides[0].correction);
        let (mut detached, _) = fixture(2, Vec3::new(0.4, 0.0, 0.0), None, None);
        for camera in &mut detached.cameras {
            camera.details.time = Some(HostTime::from_secs_f64(1.1));
        }
        let held = hands.update(
            &detached.cameras,
            &joints,
            HostTime::from_secs_f64(1.1),
            &engine.config,
            &mut FusionStats::default(),
        );
        assert_eq!(held[0].expect("bounded hold").mode, TrackingMode::Predicted);
        assert_eq!(
            held[0].expect("bounded hold").quality,
            TrackingQuality::Degraded
        );
        assert_eq!(hands.sides[0].last_fit, Some(HostTime::from_secs_f64(1.03)));
    }
}
use crate::{
    Camera, FusionConfig, FusionStats, JointEstimate2D, JointPose, buffer::seconds, geometry,
};
use mocap_core::{
    CameraKey, HAND_POINT_COUNT, HandEstimate, HandSide, HostTime, JOINT_COUNT, Joint, Point3,
    TrackingMode, TrackingQuality, Vec3,
};
use nalgebra::Vector2;

const HOLD_S: f64 = 0.4;
const PARENT: [usize; HAND_POINT_COUNT] = [
    0, 0, 1, 2, 3, 0, 5, 6, 7, 0, 9, 10, 11, 0, 13, 14, 15, 0, 17, 18, 19,
];
// Segment lengths relative to forearm length. These are weak initial priors only.
const RATIOS: [f64; HAND_POINT_COUNT] = [
    0.0, 0.15, 0.13, 0.10, 0.085, 0.28, 0.16, 0.10, 0.075, 0.30, 0.18, 0.115, 0.08, 0.285, 0.17,
    0.105, 0.075, 0.245, 0.135, 0.085, 0.065,
];

#[derive(Clone, Copy, Default)]
struct Length {
    samples: [f64; 9],
    count: u8,
    next: u8,
    time: Option<HostTime>,
}
impl Length {
    fn value(&self, prior: f64) -> f64 {
        if self.count < 3 {
            return prior;
        }
        let mut sorted = self.samples;
        sorted[..usize::from(self.count)].sort_unstable_by(f64::total_cmp);
        sorted[usize::from(self.count) / 2]
    }
    fn teach(&mut self, length: f64, prior: f64, time: HostTime) -> bool {
        if self.time.is_some_and(|last| time <= last)
            || !length.is_finite()
            || !(prior * 0.45..=prior * 1.8).contains(&length)
            || (self.count >= 3 && (length / self.value(prior) - 1.0).abs() > 0.35)
        {
            return false;
        }
        self.samples[usize::from(self.next)] = length;
        self.next = (self.next + 1) % 9;
        self.count = (self.count + 1).min(9);
        self.time = Some(time);
        true
    }
}

#[derive(Default)]
struct SideState {
    seen: [Option<HostTime>; HAND_POINT_COUNT],
    lengths: [Length; HAND_POINT_COUNT],
    anchor: Option<(Vec3, HostTime)>,
    fit: fit::Fit,
    signature: u64,
    last_fit: Option<HostTime>,
    correction: Option<Vec3>,
    multiview: [bool; HAND_POINT_COUNT],
    dirty: bool,
}

pub(super) struct Hands {
    sides: [SideState; 2],
    // Diagnostics only: more than 64 cameras still fuse, but cannot all be deduplicated.
    swap_seen: [Option<(CameraKey, HostTime)>; 64],
}
impl Default for Hands {
    fn default() -> Self {
        Self {
            sides: std::array::from_fn(|_| SideState::default()),
            swap_seen: [None; 64],
        }
    }
}

impl Hands {
    pub(super) fn invalidate(&mut self) {
        for state in &mut self.sides {
            state.dirty = true;
        }
    }
    pub(super) fn update(
        &mut self,
        cameras: &[Camera],
        joints: &[JointPose; JOINT_COUNT],
        time: HostTime,
        config: &FusionConfig,
        stats: &mut FusionStats,
    ) -> [Option<HandEstimate>; 2] {
        stats.hand_points = [0; 2];
        stats.hand_wrist_residual_m = [0.0; 2];
        let mut views = [[[None; 4]; HAND_POINT_COUNT]; 2];
        let mut ranks = [[[0.0; 4]; HAND_POINT_COUNT]; 2];
        for (camera_index, camera) in cameras.iter().enumerate() {
            if !fresh(camera, time, config) {
                continue;
            }
            let is_swapped = swapped(camera, joints, config.min_score);
            if is_swapped && let Some(at) = camera.details.time {
                let slot = self
                    .swap_seen
                    .iter()
                    .position(|old| old.is_some_and(|(key, _)| key == camera.key))
                    .or_else(|| self.swap_seen.iter().position(Option::is_none));
                if let Some(slot) = slot
                    && self.swap_seen[slot].is_none_or(|(_, last)| at > last)
                {
                    stats.hand_swapped_views += 1;
                    self.swap_seen[slot] = Some((camera.key, at));
                }
            }
            let Some(at) = camera.details.time else {
                continue;
            };
            let ramp = camera.joined_at.map_or(0.05, |joined| {
                (seconds(time, joined) / config.camera_ramp_s).clamp(0.05, 1.0)
            });
            let weight = camera.weight * ramp;
            for side in 0..2 {
                let source = if is_swapped { 1 - side } else { side };
                if camera.needs_validation {
                    let projected = finite_joint(&joints[wrist(side).index()])
                        .and_then(|p| camera.model.project(&Point3::from(p)));
                    let detected = pixel(camera, source, 0, config.min_score);
                    if !matches!((projected, detected), (Some(p), Some((q, _)))
                        if (p-q).norm() <= config.reject_px * 2.0)
                    {
                        continue;
                    }
                }
                for point in 0..HAND_POINT_COUNT {
                    let Some((pixel, score)) = pixel(camera, source, point, config.min_score)
                    else {
                        continue;
                    };
                    let mut view = geometry::View::new(
                        camera.model,
                        JointEstimate2D {
                            pixel,
                            score,
                            observation_time: at,
                            time_uncertainty_s: camera.details.uncertainty_s,
                            interpolated: false,
                        },
                        weight,
                    );
                    view.camera_index = camera_index;
                    if view.is_valid() {
                        insert_view(
                            &mut views[side][point],
                            &mut ranks[side][point],
                            view,
                            score * weight,
                        );
                    }
                }
            }
        }
        std::array::from_fn(|side| {
            self.sides[side].update(&views[side], joints, side, time, config, stats)
        })
    }
}

impl SideState {
    fn update(
        &mut self,
        views: &PointViews,
        joints: &[JointPose; JOINT_COUNT],
        side: usize,
        time: HostTime,
        config: &FusionConfig,
        stats: &mut FusionStats,
    ) -> Option<HandEstimate> {
        let wrist_pose = &joints[wrist(side).index()];
        let body_anchor = finite_joint(wrist_pose);
        let newest = views
            .iter()
            .flatten()
            .flatten()
            .map(|v| v.estimate.observation_time)
            .max();
        let signature = views.iter().flatten().flatten().fold(0_u64, |hash, v| {
            hash.wrapping_mul(1099511628211)
                .wrapping_add(v.estimate.observation_time.0 as u64)
                .wrapping_add(v.camera_index as u64)
        });
        let changed = newest.is_some()
            && (self.dirty || self.last_fit.is_none() || self.signature != signature);
        let mut measured = [None; HAND_POINT_COUNT];
        if changed {
            for point in 0..HAND_POINT_COUNT {
                measured[point] = geometry::triangulate_detail(&views[point], config);
            }
        }
        let anchor = body_anchor
            .or_else(|| measured[0].map(|m| m.position))
            .or_else(|| {
                self.anchor
                    .filter(|(_, at)| (0.0..=hold_s(config)).contains(&seconds(time, *at)))
                    .map(|(p, _)| p)
            })?;
        if let Some(at) = measured[0]
            .map(|m| m.time)
            .or_else(|| body_anchor.and(wrist_pose.observation_time))
        {
            self.anchor = Some((anchor, at));
        }
        let forearm_vector = finite_joint(&joints[elbow(side).index()]).map(|p| anchor - p);
        let forearm = forearm_vector
            .map(|v| v.norm())
            .filter(|v| (0.12..=0.5).contains(v))
            .unwrap_or(config.completion_lengths_m[4]);
        let raw_wrist = measured[0]
            .map(|m| m.position)
            .or_else(|| views[0][0].and_then(|v| plane_point(&v, anchor)));
        let correction = raw_wrist.map_or(self.correction.unwrap_or_default(), |p| anchor - p);
        let attached = correction.norm() <= 0.20;
        if body_anchor.is_some() {
            stats.hand_wrist_residual_m[side] = correction.norm();
        }
        if changed && attached {
            if self
                .last_fit
                .is_some_and(|at| seconds(time, at) > hold_s(config))
            {
                self.fit.initialized = false;
                self.seen.fill(None);
                self.correction = None;
            }
            // A hand detector and the body detector need not share the exact
            // wrist centre. Keep that alignment, but do not let independent
            // single-landmark jitter translate every finger on each frame.
            let dt = self
                .last_fit
                .map_or(0.2, |at| seconds(newest.unwrap_or(time), at));
            let alpha = (dt.max(0.0) / (0.15 + dt.max(0.0))).clamp(0.0, 1.0);
            let fitted_correction = self
                .correction
                .map_or(correction, |old| old + (correction - old) * alpha);
            self.correction = Some(fitted_correction);
            for (point, point_views) in views.iter().enumerate() {
                if let Some(at) = point_views
                    .iter()
                    .flatten()
                    .map(|v| v.estimate.observation_time)
                    .max()
                {
                    self.seen[point] = Some(self.seen[point].map_or(at, |old| old.max(at)));
                }
            }
            let palm_points = std::array::from_fn(|point| {
                measured[point]
                    .map(|m| m.position + correction)
                    .or_else(|| views[point][0].and_then(|v| plane_point(&v, anchor)))
            });
            if !self.fit.initialized {
                let palm = Palm::from_points(anchor, &palm_points, side).or_else(|| {
                    let distal = forearm_vector?.try_normalize(1e-6)?;
                    let toward = views.iter().flatten().flatten().next()?.center - anchor;
                    let normal = (toward - distal * distal.dot(&toward)).try_normalize(1e-6)?;
                    Some(Palm { distal, normal })
                })?;
                self.fit.initialize(palm, forearm, side);
            }
            // Learn only well-conditioned, low-residual, adequately resolved
            // multiview links. A slow step prevents noisy lengths driving curl.
            for point in 1..HAND_POINT_COUNT {
                let parent = PARENT[point];
                if let (Some(child), Some(root)) = (measured[point], measured[parent])
                    && child.quality == TrackingQuality::Good
                    && root.quality == TrackingQuality::Good
                    && child.error_px < 2.0
                    && root.error_px < 2.0
                    && views[point].iter().flatten().any(|v| {
                        v.camera
                            .project(&Point3::from(root.position))
                            .is_some_and(|p| (p - v.estimate.pixel).norm() > 12.0)
                    })
                    && self.lengths[point].teach(
                        (child.position - root.position).norm(),
                        forearm * RATIOS[point],
                        child.time.min(root.time),
                    )
                {
                    let target = self.lengths[point].value(forearm * RATIOS[point]);
                    self.fit.lengths[point] += 0.015 * (target - self.fit.lengths[point]);
                }
            }
            let active = std::array::from_fn(|finger| self.finger_seen(finger, time, config));
            let elapsed = self
                .last_fit
                .map_or(0.1, |at| seconds(newest.unwrap_or(time), at));
            self.fit
                .solve(views, anchor - fitted_correction, side, active, elapsed);
            let fitted_points = self.fit.points(side);
            self.multiview = std::array::from_fn(|point| {
                measured[point].is_some_and(|m| {
                    m.quality == TrackingQuality::Good
                        && views[point].iter().enumerate().all(|(slot, v)| {
                            !m.inliers[slot]
                                || v.is_none_or(|v| {
                                    geometry::residual(
                                        &v,
                                        anchor - fitted_correction + fitted_points[point],
                                    ) <= config.reject_px
                                })
                        })
                })
            });
            self.last_fit = newest;
            self.signature = signature;
            self.dirty = false;
        }
        if !self.fit.initialized {
            return None;
        }
        let model = self.fit.points(side);
        let mut points = [None; HAND_POINT_COUNT];
        points[0] = Some(anchor);
        let mut all_multi = true;
        let mut inferred = false;
        let mut current = false;
        let mut latest = None;
        for finger in 0..5 {
            let base = 1 + finger * 4;
            let active = self.finger_seen(finger, time, config);
            for point in base..base + 4 {
                let recent = self.seen[point]
                    .is_some_and(|at| (0.0..=hold_s(config)).contains(&seconds(time, at)));
                // Palm-only evidence never creates unseen distal finger links.
                if active || (point == base && recent) {
                    points[point] = Some(anchor + model[point]);
                    all_multi &= attached
                        && self.multiview[point]
                        && views[point].iter().flatten().count() >= 2;
                    inferred |= !attached || views[point].iter().all(Option::is_none);
                    current |= attached && views[point].iter().any(Option::is_some);
                    if let Some(at) = self.seen[point] {
                        latest = Some(latest.map_or(at, |old: HostTime| old.max(at)));
                    }
                }
            }
        }
        let count = points.iter().flatten().count();
        if count < 2 {
            return None;
        }
        let latest = latest?;
        stats.hand_points[side] = count as u8;
        let mode = if !current {
            TrackingMode::Predicted
        } else if inferred {
            TrackingMode::Inferred
        } else if all_multi {
            TrackingMode::MultiView
        } else {
            TrackingMode::Monocular
        };
        Some(HandEstimate {
            side: HandSide::BOTH[side],
            points,
            quality: if all_multi && !inferred && wrist_pose.quality != TrackingQuality::Degraded {
                TrackingQuality::Good
            } else {
                TrackingQuality::Degraded
            },
            mode,
            time: latest,
            observation_age_s: seconds(time, latest).max(0.0) as f32,
        })
    }

    fn finger_seen(&self, finger: usize, time: HostTime, config: &FusionConfig) -> bool {
        self.seen[1 + finger * 4..5 + finger * 4]
            .iter()
            .filter(|at| at.is_some_and(|at| (0.0..=hold_s(config)).contains(&seconds(time, at))))
            .count()
            >= 2
    }
}

fn wrist(side: usize) -> Joint {
    if side == 0 {
        Joint::LeftWrist
    } else {
        Joint::RightWrist
    }
}
fn elbow(side: usize) -> Joint {
    if side == 0 {
        Joint::LeftElbow
    } else {
        Joint::RightElbow
    }
}
fn finite_joint(joint: &JointPose) -> Option<Vec3> {
    joint.position.filter(|position| {
        joint.quality != TrackingQuality::Lost && position.iter().all(|v| v.is_finite())
    })
}
fn fresh(camera: &Camera, time: HostTime, config: &FusionConfig) -> bool {
    camera.weight.is_finite()
        && camera.weight > 0.0
        && camera.details.uncertainty_s.is_finite()
        && (0.0..=0.03).contains(&camera.details.uncertainty_s)
        && camera.details.time.is_some_and(|at| {
            (0.0..=config.buffer.nearest_limit_s.min(0.1)).contains(&seconds(time, at))
        })
}
fn pixel(
    camera: &Camera,
    side: usize,
    point: usize,
    min_score: f64,
) -> Option<(Vector2<f64>, f64)> {
    let p = camera.details.points[side * HAND_POINT_COUNT + point]?;
    let score = f64::from(p.score);
    (p.u.is_finite() && p.v.is_finite() && score.is_finite() && score >= min_score && score > 0.0)
        .then_some((Vector2::new(f64::from(p.u), f64::from(p.v)), score.min(1.0)))
}
fn swapped(camera: &Camera, joints: &[JointPose; JOINT_COUNT], min_score: f64) -> bool {
    let projected = std::array::from_fn::<_, 2, _>(|side| {
        camera
            .model
            .project(&Point3::from(finite_joint(&joints[wrist(side).index()])?))
    });
    let [Some(left), Some(right)] = projected else {
        return false;
    };
    if (left - right).norm() < 16.0 {
        return false;
    }
    let mut normal = 0.0;
    let mut reverse = 0.0;
    let mut count = 0;
    for side in 0..2 {
        if let Some((p, _)) = pixel(camera, side, 0, min_score) {
            let expected = if side == 0 { left } else { right };
            let opposite = if side == 0 { right } else { left };
            normal += (p - expected).norm();
            reverse += (p - opposite).norm();
            count += 1;
        }
    }
    count > 0 && reverse + 8.0 * f64::from(count) < normal * 0.65
}

#[derive(Clone, Copy)]
struct Palm {
    distal: Vec3,
    normal: Vec3,
}
impl Palm {
    fn from_points(
        anchor: Vec3,
        points: &[Option<Vec3>; HAND_POINT_COUNT],
        side: usize,
    ) -> Option<Self> {
        let index = points[5]?;
        let little = points[17]?;
        let middle = points[9].unwrap_or((index + little) * 0.5);
        let distal = (middle - anchor).try_normalize(1e-6)?;
        let across = (index - little).try_normalize(1e-6)?;
        let mut normal = across.cross(&distal);
        if normal.norm_squared() < 0.04 {
            return None;
        }
        normal = normal.try_normalize(1e-6)?;
        // Ordered anatomical landmarks distinguish the palm from its back.
        if side == HandSide::Left.index() {
            normal = -normal;
        }
        Some(Self { distal, normal })
    }
}

fn plane_point(view: &geometry::View, anchor: Vec3) -> Option<Vec3> {
    let forward = view.camera.extrinsics.rotation.inverse() * Vec3::z();
    let denominator = view.ray.dot(&forward);
    if denominator <= 1e-6 {
        return None;
    }
    let distance = (anchor - view.center).dot(&forward) / denominator;
    (distance > 0.0).then_some(view.center + view.ray * distance)
}
fn hold_s(config: &FusionConfig) -> f64 {
    config.completion_hold_s.clamp(0.0, HOLD_S)
}

type PointViews = [[Option<geometry::View>; 4]; HAND_POINT_COUNT];

// Undistort each view once; streaming replacement rewards angular diversity.
fn insert_view(
    views: &mut [Option<geometry::View>; 4],
    ranks: &mut [f64; 4],
    view: geometry::View,
    weight: f64,
) {
    let slot = views.iter().position(Option::is_none).or_else(|| {
        let rank = |v: &geometry::View, base: f64| {
            base * (0.05
                + views
                    .iter()
                    .flatten()
                    .filter(|other| other.camera_index != v.camera_index)
                    .map(|other| other.ray.cross(&v.ray).norm())
                    .fold(0.0, f64::max))
        };
        let worst = (0..4).min_by(|&a, &b| {
            let a_rank = views[a].as_ref().map_or(0.0, |v| rank(v, ranks[a]));
            let b_rank = views[b].as_ref().map_or(0.0, |v| rank(v, ranks[b]));
            a_rank.total_cmp(&b_rank)
        })?;
        (rank(&view, weight) > views[worst].as_ref().map_or(0.0, |v| rank(v, ranks[worst])))
            .then_some(worst)
    });
    if let Some(slot) = slot {
        views[slot] = Some(view);
        ranks[slot] = weight;
        let strongest = (0..4)
            .max_by(|&a, &b| ranks[a].total_cmp(&ranks[b]))
            .unwrap_or(0);
        views.swap(0, strongest);
        ranks.swap(0, strongest);
    }
}
