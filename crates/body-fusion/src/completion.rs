//! Evidence-connected completion. Generated points never teach lengths or refresh holds.
use crate::{FusionConfig, FusionStats, JointPose, RegionCoverage, buffer::seconds};
use mocap_core::{
    HostTime, JOINT_COUNT, Joint, Quat, TrackerPose, TrackingMode, TrackingQuality, Vec3,
    VrPoseSample,
};
use nalgebra::{Matrix3, Rotation3};

const SIDES: [[Joint; 6]; 2] = [
    [
        Joint::LeftShoulder,
        Joint::LeftElbow,
        Joint::LeftWrist,
        Joint::LeftHip,
        Joint::LeftKnee,
        Joint::LeftAnkle,
    ],
    [
        Joint::RightShoulder,
        Joint::RightElbow,
        Joint::RightWrist,
        Joint::RightHip,
        Joint::RightKnee,
        Joint::RightAnkle,
    ],
];

#[derive(Clone, Copy)]
struct Length {
    samples: [f64; 31],
    count: usize,
    next: usize,
    time: Option<HostTime>,
}
impl Default for Length {
    fn default() -> Self {
        Self {
            samples: [0.0; 31],
            count: 0,
            next: 0,
            time: None,
        }
    }
}
impl Length {
    fn median(&self) -> Option<f64> {
        if self.count < 3 {
            return None;
        }
        let mut values = self.samples;
        values[..self.count].sort_unstable_by(f64::total_cmp);
        Some(values[self.count / 2])
    }
    fn add(&mut self, length: f64, time: HostTime, learning_gate: f64) {
        if self.time.is_some_and(|old| time <= old) || !(0.05..=1.0).contains(&length) {
            return;
        }
        // The broad rejection gate protects outputs; this tighter gate protects learning.
        if self
            .median()
            .is_some_and(|m| (m - length).abs() > m * learning_gate)
        {
            return;
        }
        self.samples[self.next] = length;
        self.next = (self.next + 1) % self.samples.len();
        self.count = (self.count + 1).min(self.samples.len());
        self.time = Some(time);
    }
}
#[derive(Clone, Copy)]
struct Frame {
    origin: Vec3,
    rotation: Quat,
    time: HostTime,
    mode: TrackingMode,
}
#[derive(Clone, Copy)]
struct Held {
    point: JointPose,
    local: Option<Vec3>,
}

#[derive(Default)]
pub(crate) struct Completion {
    lengths: [Length; 11],
    history: [Option<Held>; JOINT_COUNT],
    frame: Option<Frame>,
}
fn point(j: &[JointPose; JOINT_COUNT], id: Joint) -> Option<Vec3> {
    j[id.index()].position
}
fn measured(j: &JointPose) -> bool {
    j.position.is_some()
        && j.quality != TrackingQuality::Lost
        && matches!(j.mode, TrackingMode::MultiView | TrackingMode::Monocular)
}
fn at(j: &[JointPose; JOINT_COUNT], ids: &[Joint]) -> Option<HostTime> {
    let mut time = None;
    for id in ids {
        let t = j[id.index()].observation_time?;
        time = Some(time.map_or(t, |old: HostTime| old.min(t)));
    }
    time
}
fn lost(j: &mut JointPose) {
    j.position = None;
    j.quality = TrackingQuality::Lost;
    j.views = 0;
}

impl Completion {
    fn length(&self, index: usize, config: &FusionConfig) -> f64 {
        self.lengths[index].median().unwrap_or(
            config.completion_lengths_m[if index < 3 {
                index
            } else {
                3 + (index - 3) % 4
            }],
        )
    }
    #[allow(clippy::too_many_arguments)] // Fixed arrays are borrowed; no hot-path scratch allocation.
    fn segment(
        &mut self,
        index: usize,
        a: Joint,
        b: Joint,
        raw: &[JointPose; JOINT_COUNT],
        joints: &mut [JointPose; JOINT_COUNT],
        rejected: &mut [bool; JOINT_COUNT],
        stats: &mut FusionStats,
        config: &FusionConfig,
    ) {
        let (Some(pa), Some(pb)) = (point(raw, a), point(raw, b)) else {
            return;
        };
        if rejected[a.index()]
            || rejected[b.index()]
            || !measured(&raw[a.index()])
            || !measured(&raw[b.index()])
        {
            return;
        }
        let length = (pb - pa).norm();
        if self.lengths[index].median().is_some_and(|m| {
            length < m * config.completion_length_ratios[0]
                || length > m * config.completion_length_ratios[1]
        }) {
            rejected[b.index()] = true;
            lost(&mut joints[b.index()]);
            stats.rejected_bone_measurements += 1;
            return;
        }
        if [a, b].iter().all(|id| {
            raw[id.index()].quality == TrackingQuality::Good
                && raw[id.index()].mode == TrackingMode::MultiView
        }) && let Some(time) = at(raw, &[a, b])
        {
            self.lengths[index].add(length, time, config.completion_learning_gate);
        }
    }
    pub fn complete(
        &mut self,
        joints: &mut [JointPose; JOINT_COUNT],
        raw: &[JointPose; JOINT_COUNT],
        vr: &[Option<VrPoseSample>; 3],
        time: HostTime,
        config: &FusionConfig,
        stats: &mut FusionStats,
    ) {
        let mut rejected = [false; JOINT_COUNT];
        for j in joints.iter_mut() {
            if j.position.is_some_and(|p| !p.iter().all(|v| v.is_finite()))
                || j.observation_time
                    .is_none_or(|t| seconds(time, t) > config.completion_hold_s)
            {
                lost(j);
            }
        }
        self.segment(
            1,
            Joint::LeftShoulder,
            Joint::RightShoulder,
            raw,
            joints,
            &mut rejected,
            stats,
            config,
        );
        self.segment(
            2,
            Joint::LeftHip,
            Joint::RightHip,
            raw,
            joints,
            &mut rejected,
            stats,
            config,
        );
        let torso_ids = [
            Joint::LeftShoulder,
            Joint::RightShoulder,
            Joint::LeftHip,
            Joint::RightHip,
        ];
        if torso_ids
            .iter()
            .all(|id| measured(&raw[id.index()]) && !rejected[id.index()])
        {
            let length = ((point(raw, torso_ids[0]).expect("measured")
                + point(raw, torso_ids[1]).expect("measured")
                - point(raw, torso_ids[2]).expect("measured")
                - point(raw, torso_ids[3]).expect("measured"))
                * 0.5)
                .norm();
            if self.lengths[0].median().is_some_and(|m| {
                length < m * config.completion_length_ratios[0]
                    || length > m * config.completion_length_ratios[1]
            }) {
                for id in &torso_ids[2..] {
                    lost(&mut joints[id.index()]);
                    rejected[id.index()] = true;
                }
                stats.rejected_bone_measurements += 1;
            } else if torso_ids.iter().all(|id| {
                raw[id.index()].quality == TrackingQuality::Good
                    && raw[id.index()].mode == TrackingMode::MultiView
            }) && let Some(t) = at(raw, &torso_ids)
            {
                self.lengths[0].add(length, t, config.completion_learning_gate);
            }
        }
        for (side, ids) in SIDES.iter().enumerate() {
            for (k, (a, b)) in [
                (ids[0], ids[1]),
                (ids[1], ids[2]),
                (ids[3], ids[4]),
                (ids[4], ids[5]),
            ]
            .into_iter()
            .enumerate()
            {
                self.segment(
                    3 + side * 4 + k,
                    a,
                    b,
                    raw,
                    joints,
                    &mut rejected,
                    stats,
                    config,
                );
            }
        }
        // A fresh VR wrist is connected evidence, never a synthetic idle endpoint.
        for (side, ids) in SIDES.iter().enumerate() {
            if (joints[ids[2].index()].position.is_none()
                || joints[ids[2].index()].mode == TrackingMode::Predicted)
                && let Some(sample) = vr[side + 1]
                    .filter(|v| (0.0..=config.vr_max_age_s).contains(&seconds(time, v.received_at)))
            {
                set(
                    joints,
                    ids[2],
                    sample.pose.position + sample.pose.rotation * config.wrist_joint_offsets[side],
                    sample.received_at,
                    TrackingMode::Inferred,
                );
            }
        }
        let pair = |j: &[JointPose; JOINT_COUNT], a, b| Some((point(j, a)? + point(j, b)?) * 0.5);
        let shoulders = pair(joints, Joint::LeftShoulder, Joint::RightShoulder);
        let hips = pair(joints, Joint::LeftHip, Joint::RightHip);
        let recent = self
            .frame
            .filter(|f| seconds(time, f.time) <= config.completion_hold_s);
        let fresh_head =
            vr[0].filter(|v| (0.0..=config.vr_max_age_s).contains(&seconds(time, v.received_at)));
        // Ears measure the neck line without the nose's forward attachment offset.
        // A fresh configured HMD point supplies it when camera head evidence is absent.
        let camera_head = pair(joints, Joint::LeftEar, Joint::RightEar);
        let head = camera_head.or_else(|| {
            fresh_head.map(|h| h.pose.position + h.pose.rotation * config.head_joint_offset)
        });
        let frame = shoulders
            .or_else(|| {
                hips.map(|h| {
                    h + recent.map_or(Vec3::y(), |f| f.rotation * Vec3::y())
                        * self.length(0, config)
                })
            })
            .and_then(|origin| {
                let (left, right, ids) = if shoulders.is_some() {
                    (
                        point(joints, Joint::LeftShoulder)?,
                        point(joints, Joint::RightShoulder)?,
                        [Joint::LeftShoulder, Joint::RightShoulder],
                    )
                } else {
                    (
                        point(joints, Joint::LeftHip)?,
                        point(joints, Joint::RightHip)?,
                        [Joint::LeftHip, Joint::RightHip],
                    )
                };
                let x = (right - left).try_normalize(1e-6)?;
                let up = match (shoulders, hips) {
                    (Some(s), Some(h)) => s - h,
                    _ => head.map_or_else(
                        || recent.map_or(Vec3::y(), |f| f.rotation * Vec3::y()),
                        |h| h - origin,
                    ),
                };
                let z = x.cross(&up).try_normalize(1e-6)?;
                let y = z.cross(&x);
                let mut t = at(joints, &ids)?;
                let mut mode = ids.iter().fold(TrackingMode::MultiView, |m, id| {
                    worst_mode(m, joints[id.index()].mode)
                });
                if shoulders.is_some() && hips.is_some() {
                    t = t.min(at(joints, &[Joint::LeftHip, Joint::RightHip])?);
                    for id in [Joint::LeftHip, Joint::RightHip] {
                        mode = worst_mode(mode, joints[id.index()].mode);
                    }
                } else if camera_head.is_some() {
                    t = t.min(at(joints, &[Joint::LeftEar, Joint::RightEar])?);
                    for id in [Joint::LeftEar, Joint::RightEar] {
                        mode = worst_mode(mode, joints[id.index()].mode);
                    }
                } else if let Some(h) = fresh_head {
                    t = t.min(h.received_at);
                }
                Some(Frame {
                    origin,
                    rotation: Quat::from_rotation_matrix(&Rotation3::from_matrix_unchecked(
                        Matrix3::from_columns(&[x, y, z]),
                    )),
                    time: t,
                    mode,
                })
            })
            .or(recent);
        if let Some(frame) = frame {
            self.frame = Some(frame);
            let x = frame.rotation * Vec3::x();
            for (a, b, index) in [
                (Joint::LeftShoulder, Joint::RightShoulder, 1),
                (Joint::LeftHip, Joint::RightHip, 2),
            ] {
                match (point(joints, a), point(joints, b)) {
                    (Some(p), None) => infer(
                        joints,
                        b,
                        p + x * self.length(index, config),
                        &[a],
                        Some((frame.time, frame.mode)),
                    ),
                    (None, Some(p)) => infer(
                        joints,
                        a,
                        p - x * self.length(index, config),
                        &[b],
                        Some((frame.time, frame.mode)),
                    ),
                    _ => {}
                }
            }
            if point(joints, Joint::LeftHip).is_none()
                && point(joints, Joint::RightHip).is_none()
                && let Some(s) = pair(joints, Joint::LeftShoulder, Joint::RightShoulder)
            {
                let centre = s - frame.rotation * Vec3::y() * self.length(0, config);
                for (id, sign) in [(Joint::LeftHip, -1.0), (Joint::RightHip, 1.0)] {
                    infer(
                        joints,
                        id,
                        centre + x * (sign * self.length(2, config) * 0.5),
                        &[Joint::LeftShoulder, Joint::RightShoulder],
                        Some((frame.time, frame.mode)),
                    );
                }
            }
        }
        self.limbs(joints, frame, config);
        // Only accepted measured joints refresh histories. Preserve original timestamps.
        for id in Joint::ALL {
            let j = joints[id.index()];
            if measured(&j)
                && !rejected[id.index()]
                && self.history[id.index()]
                    .is_none_or(|old| j.observation_time > old.point.observation_time)
            {
                self.history[id.index()] = Some(Held {
                    point: j,
                    local: frame
                        .map(|f| f.rotation.inverse() * (j.position.expect("measured") - f.origin)),
                });
            } else if (j.position.is_none() || j.mode == TrackingMode::Predicted)
                && let Some(old) = self.history[id.index()]
                && old
                    .point
                    .observation_time
                    .is_some_and(|t| seconds(time, t) <= config.completion_hold_s)
            {
                let p = match (old.local, frame) {
                    (Some(local), Some(f)) => Some(f.origin + f.rotation * local),
                    _ => old.point.position,
                };
                joints[id.index()] = JointPose {
                    position: p,
                    quality: TrackingQuality::Degraded,
                    mode: TrackingMode::Predicted,
                    views: 0,
                    ..old.point
                };
            }
        }
        self.limbs(joints, frame, config);
    }
    fn limbs(
        &self,
        joints: &mut [JointPose; JOINT_COUNT],
        frame: Option<Frame>,
        config: &FusionConfig,
    ) {
        for (side, ids) in SIDES.iter().enumerate() {
            for (leg, (a, b, c, k)) in [(ids[0], ids[1], ids[2], 0), (ids[3], ids[4], ids[5], 2)]
                .into_iter()
                .enumerate()
            {
                if joints[b.index()].position.is_some()
                    && joints[b.index()].mode != TrackingMode::Predicted
                {
                    continue;
                }
                let (Some(start), Some(end)) = (point(joints, a), point(joints, c)) else {
                    continue;
                };
                let direction = end - start;
                let Some(axis) = direction.try_normalize(1e-6) else {
                    continue;
                };
                let first = self.length(3 + side * 4 + k, config);
                let second = self.length(4 + side * 4 + k, config);
                let d = direction.norm();
                // Never move measured endpoints to force an unreachable IK solution.
                if d > first + second + config.completion_ik_slack_m
                    || d < (first - second).abs() + 1e-6
                {
                    continue;
                }
                let along =
                    ((first * first - second * second + d * d) / (2.0 * d)).clamp(-first, first);
                let default_pole = if leg == 1 {
                    -Vec3::z()
                } else {
                    Vec3::new(if side == 0 { -1.0 } else { 1.0 }, -0.3, 0.8)
                };
                let pole = self.history[b.index()]
                    .and_then(|h| {
                        h.local
                            .zip(frame)
                            .map(|(p, f)| f.origin + f.rotation * p - start)
                    })
                    .unwrap_or_else(|| frame.map_or(default_pole, |f| f.rotation * default_pole));
                let perpendicular = (pole - axis * pole.dot(&axis))
                    .try_normalize(1e-6)
                    .or_else(|| axis.cross(&Vec3::x()).try_normalize(1e-6));
                if let Some(perp) = perpendicular {
                    infer(
                        joints,
                        b,
                        start
                            + axis * along
                            + perp * (first * first - along * along).max(0.0).sqrt(),
                        &[a, c],
                        None,
                    );
                }
            }
        }
    }
}
fn set(
    joints: &mut [JointPose; JOINT_COUNT],
    id: Joint,
    p: Vec3,
    time: HostTime,
    mode: TrackingMode,
) {
    if !p.iter().all(|v| v.is_finite()) {
        return;
    }
    joints[id.index()] = JointPose {
        joint: id,
        position: Some(p),
        quality: TrackingQuality::Degraded,
        mode,
        observation_time: Some(time),
        reprojection_error_px: 0.0,
        views: 0,
    };
}
fn infer(
    joints: &mut [JointPose; JOINT_COUNT],
    id: Joint,
    p: Vec3,
    ids: &[Joint],
    extra: Option<(HostTime, TrackingMode)>,
) {
    let Some(mut time) = at(joints, ids) else {
        return;
    };
    if let Some((t, _)) = extra {
        time = time.min(t);
    }
    let mode = if extra.is_some_and(|(_, m)| m == TrackingMode::Predicted)
        || ids
            .iter()
            .any(|i| joints[i.index()].mode == TrackingMode::Predicted)
    {
        TrackingMode::Predicted
    } else {
        TrackingMode::Inferred
    };
    set(joints, id, p, time, mode);
}

/// Worst evidence wins, regardless of enum declaration order.
pub(crate) fn worst_mode(a: TrackingMode, b: TrackingMode) -> TrackingMode {
    let rank = |m| match m {
        TrackingMode::MultiView => 0,
        TrackingMode::Monocular => 1,
        TrackingMode::Inferred => 2,
        TrackingMode::Predicted => 3,
    };
    if rank(a) >= rank(b) { a } else { b }
}

#[derive(Default)]
struct Gate {
    since: Option<HostTime>,
    last: Option<TrackerPose>,
    lost_since: Option<HostTime>,
    active: bool,
    transitioning: bool,
    tick: Option<HostTime>,
}
#[derive(Default)]
pub(crate) struct TrackerGate {
    slots: [Gate; 8],
}
impl TrackerGate {
    pub fn apply(&mut self, trackers: &mut [TrackerPose], time: HostTime, config: &FusionConfig) {
        for t in trackers {
            let g = &mut self.slots[usize::from(t.role.default_osc_id() - 1)];
            let dt = g
                .tick
                .map_or(0.0, |at| seconds(time, at).clamp(0.0, 1.0 / 15.0));
            g.tick = Some(time);
            let available = t.quality != TrackingQuality::Lost
                && f64::from(t.observation_age_s) <= config.completion_hold_s + 1e-7;
            if !available {
                g.since = None;
                g.active = false;
                g.lost_since.get_or_insert(time);
                t.quality = TrackingQuality::Lost;
                t.rotation_quality = TrackingQuality::Lost;
                continue;
            }
            let since = *g.since.get_or_insert(time);
            if !g.active {
                if seconds(time, since) + 1e-9 < config.tracker_acquire_s {
                    t.quality = TrackingQuality::Lost;
                    t.rotation_quality = TrackingQuality::Lost;
                    continue;
                }
                g.transitioning =
                    g.last.is_some() && g.lost_since.is_some_and(|lost| seconds(time, lost) <= 1.0);
                g.active = true;
                g.lost_since = None;
            }
            if g.transitioning
                && let Some(last) = g.last
            {
                let gain = 1.0 - (-dt / config.tracker_blend_s).exp();
                let delta = t.pose.position - last.pose.position;
                let distance = delta.norm();
                let limit = config
                    .tracker_max_step_m
                    .min(config.tracker_recovery_speed_m_s * dt);
                t.pose.position =
                    last.pose.position + delta * gain.min(limit / distance.max(1e-12));
                t.pose.rotation = last.pose.rotation.slerp(&t.pose.rotation, gain);
                g.transitioning =
                    distance > 0.001 || last.pose.rotation.angle_to(&t.pose.rotation) > 0.01;
            }
            g.last = Some(*t);
        }
    }
}

pub(crate) fn coverage(joints: &[JointPose; JOINT_COUNT], stats: &mut FusionStats) {
    stats.measured_multiview_joints = 0;
    stats.measured_monocular_joints = 0;
    stats.inferred_joints = 0;
    stats.held_joints = 0;
    for j in joints
        .iter()
        .filter(|j| j.position.is_some() && j.quality != TrackingQuality::Lost)
    {
        match j.mode {
            TrackingMode::MultiView => stats.measured_multiview_joints += 1,
            TrackingMode::Monocular => stats.measured_monocular_joints += 1,
            TrackingMode::Inferred => stats.inferred_joints += 1,
            TrackingMode::Predicted => stats.held_joints += 1,
        }
    }
    let regions: [&[Joint]; 5] = [
        &[
            Joint::LeftShoulder,
            Joint::RightShoulder,
            Joint::LeftHip,
            Joint::RightHip,
        ],
        &SIDES[0][..3],
        &SIDES[1][..3],
        &SIDES[0][3..],
        &SIDES[1][3..],
    ];
    for (r, ids) in stats.coverage.iter_mut().zip(regions) {
        *r = RegionCoverage::default();
        for id in ids {
            let j = &joints[id.index()];
            if j.position.is_none() || j.quality == TrackingQuality::Lost {
                r.lost += 1;
                continue;
            }
            match j.mode {
                TrackingMode::MultiView => r.multiview += 1,
                TrackingMode::Monocular => r.monocular += 1,
                TrackingMode::Inferred => r.inferred += 1,
                TrackingMode::Predicted => r.held += 1,
            }
            if measured(j) {
                r.views = if r.views == 0 {
                    j.views
                } else {
                    r.views.min(j.views)
                };
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mocap_core::{Pose3, TrackerRole, VrDevice};

    fn measured_at(t: f64) -> [JointPose; JOINT_COUNT] {
        let mut joints = crate::FusionOutput::default().joints;
        for (id, p) in [
            (Joint::LeftShoulder, Vec3::new(-0.2, 1.4, 0.0)),
            (Joint::RightShoulder, Vec3::new(0.2, 1.4, 0.0)),
            (Joint::LeftHip, Vec3::new(-0.14, 0.92, 0.0)),
            (Joint::RightHip, Vec3::new(0.14, 0.92, 0.0)),
            (Joint::LeftElbow, Vec3::new(-0.2, 1.1, 0.0)),
            (Joint::LeftWrist, Vec3::new(-0.2, 0.84, 0.0)),
        ] {
            joints[id.index()] = JointPose {
                joint: id,
                position: Some(p),
                quality: TrackingQuality::Good,
                mode: TrackingMode::MultiView,
                observation_time: Some(HostTime::from_secs_f64(t)),
                views: 2,
                reprojection_error_px: 0.0,
            };
        }
        joints
    }

    #[test]
    fn outlier_rejection_preserves_medians_and_never_teaches_inference() {
        let config = FusionConfig::default();
        let mut state = Completion::default();
        let mut stats = FusionStats::default();
        for frame in 0..20 {
            let t = frame as f64 / 60.0;
            let raw = measured_at(t);
            let mut out = raw;
            state.complete(
                &mut out,
                &raw,
                &[None; 3],
                HostTime::from_secs_f64(t),
                &config,
                &mut stats,
            );
        }
        let learned = state.lengths[3].median().expect("learned arm");
        let mut raw = measured_at(0.5);
        raw[Joint::LeftElbow.index()].position = Some(Vec3::new(-0.2, 2.5, 0.0));
        let mut out = raw;
        state.complete(
            &mut out,
            &raw,
            &[None; 3],
            HostTime::from_secs_f64(0.5),
            &config,
            &mut stats,
        );
        assert!(stats.rejected_bone_measurements > 0);
        assert_eq!(out[Joint::LeftElbow.index()].mode, TrackingMode::Inferred);
        assert!(
            (point(&out, Joint::LeftElbow).expect("IK") - Vec3::new(-0.2, 1.1, 0.0)).norm() < 1e-6
        );
        assert_eq!(state.lengths[3].median(), Some(learned));
    }

    #[test]
    fn holds_follow_the_body_but_never_refresh_their_timestamp() {
        let config = FusionConfig::default();
        let mut state = Completion::default();
        let mut stats = FusionStats::default();
        let raw = measured_at(0.0);
        let mut out = raw;
        state.complete(&mut out, &raw, &[None; 3], HostTime(0), &config, &mut stats);
        for t in [0.1, 0.2, 0.29, 0.31] {
            let mut raw = measured_at(t);
            lost(&mut raw[Joint::LeftElbow.index()]);
            lost(&mut raw[Joint::LeftWrist.index()]);
            for j in &mut raw {
                j.position = j.position.map(|p| p + Vec3::x() * t);
            }
            let mut out = raw;
            state.complete(
                &mut out,
                &raw,
                &[None; 3],
                HostTime::from_secs_f64(t),
                &config,
                &mut stats,
            );
            let wrist = out[Joint::LeftWrist.index()];
            if t < 0.3 {
                assert_eq!(wrist.mode, TrackingMode::Predicted);
                assert_eq!(wrist.observation_time, Some(HostTime(0)));
                assert!(
                    (wrist.position.expect("held") - Vec3::new(-0.2 + t, 0.84, 0.0)).norm() < 1e-9
                );
            } else {
                assert!(wrist.position.is_none());
            }
        }
    }

    #[test]
    fn vr_wrist_is_inferred_only_while_fresh_and_cannot_refresh_a_hold() {
        let config = FusionConfig::default();
        let mut state = Completion::default();
        let mut stats = FusionStats::default();
        let mut raw = measured_at(0.0);
        lost(&mut raw[Joint::LeftWrist.index()]);
        let vr = [
            None,
            Some(VrPoseSample {
                device: VrDevice::LeftWrist,
                pose: Pose3 {
                    position: Vec3::new(-0.2, 0.84, 0.0),
                    rotation: Quat::identity(),
                },
                received_at: HostTime(0),
            }),
            None,
        ];
        let mut out = raw;
        state.complete(&mut out, &raw, &vr, HostTime(0), &config, &mut stats);
        assert_eq!(out[Joint::LeftWrist.index()].mode, TrackingMode::Inferred);
        let mut out = crate::FusionOutput::default().joints;
        let empty = out;
        state.complete(
            &mut out,
            &empty,
            &vr,
            HostTime::from_secs_f64(0.41),
            &config,
            &mut stats,
        );
        assert!(out.iter().all(|j| j.position.is_none()));
    }

    #[test]
    fn reappearance_blending_uses_elapsed_ticks_and_long_losses_reset() {
        fn run(hz: f64, long: bool) -> f64 {
            let config = FusionConfig::default();
            let mut gate = TrackerGate::default();
            let mut result = 0.0;
            for tick in 0..(hz * 3.0) as usize {
                let t = tick as f64 / hz;
                let end = if long { 2.0 } else { 1.0 };
                let mut trackers = [TrackerPose {
                    role: TrackerRole::Hip,
                    pose: Pose3 {
                        position: Vec3::x() * if t >= end { 0.5 } else { 0.0 },
                        rotation: Quat::identity(),
                    },
                    quality: if (0.5..end).contains(&t) {
                        TrackingQuality::Lost
                    } else {
                        TrackingQuality::Good
                    },
                    mode: TrackingMode::MultiView,
                    rotation_quality: TrackingQuality::Good,
                    time: HostTime::from_secs_f64(t),
                    observation_age_s: 0.0,
                }];
                gate.apply(&mut trackers, HostTime::from_secs_f64(t), &config);
                if (t - (end + 0.4)).abs() < 1e-7 {
                    result = trackers[0].pose.position.x;
                }
            }
            result
        }
        assert!((run(30.0, false) - run(60.0, false)).abs() < 0.035);
        assert_eq!(run(60.0, true), 0.5);
    }

    #[test]
    fn nonfinite_inputs_cannot_create_completed_points() {
        let config = FusionConfig::default();
        let mut raw = measured_at(0.0);
        raw[Joint::LeftHip.index()].position = Some(Vec3::repeat(f64::NAN));
        let mut out = raw;
        Completion::default().complete(
            &mut out,
            &raw,
            &[None; 3],
            HostTime(0),
            &config,
            &mut FusionStats::default(),
        );
        assert!(
            out.iter()
                .filter_map(|j| j.position)
                .all(|p| p.iter().all(|v| v.is_finite()))
        );
    }

    #[test]
    fn a_known_torso_frame_completes_one_missing_shoulder_or_hip() {
        let config = FusionConfig::default();
        for missing in [
            Joint::LeftShoulder,
            Joint::RightShoulder,
            Joint::LeftHip,
            Joint::RightHip,
        ] {
            let mut state = Completion::default();
            let mut stats = FusionStats::default();
            for frame in 0..10 {
                let time = frame as f64 / 60.0;
                let raw = measured_at(time);
                let mut out = raw;
                state.complete(
                    &mut out,
                    &raw,
                    &[None; 3],
                    HostTime::from_secs_f64(time),
                    &config,
                    &mut stats,
                );
            }
            let mut raw = measured_at(0.2);
            let expected = raw[missing.index()].position.expect("truth");
            lost(&mut raw[missing.index()]);
            let mut out = raw;
            state.complete(
                &mut out,
                &raw,
                &[None; 3],
                HostTime::from_secs_f64(0.2),
                &config,
                &mut stats,
            );
            assert_eq!(out[missing.index()].mode, TrackingMode::Inferred);
            assert!((out[missing.index()].position.expect("mirrored") - expected).norm() < 1e-9);
        }
    }

    #[test]
    fn inferred_torso_preserves_held_head_support_age_and_mode() {
        let config = FusionConfig::default();
        let mut raw = measured_at(0.1);
        for id in [Joint::LeftHip, Joint::RightHip] {
            lost(&mut raw[id.index()]);
        }
        for (id, x) in [(Joint::LeftEar, -0.08), (Joint::RightEar, 0.08)] {
            raw[id.index()] = JointPose {
                joint: id,
                position: Some(Vec3::new(x, 1.7, 0.0)),
                quality: TrackingQuality::Degraded,
                mode: TrackingMode::Predicted,
                observation_time: Some(HostTime(0)),
                views: 0,
                reprojection_error_px: 0.0,
            };
        }
        let mut out = raw;
        Completion::default().complete(
            &mut out,
            &raw,
            &[None; 3],
            HostTime::from_secs_f64(0.1),
            &config,
            &mut FusionStats::default(),
        );
        assert_eq!(out[Joint::LeftHip.index()].mode, TrackingMode::Predicted);
        assert_eq!(
            out[Joint::LeftHip.index()].observation_time,
            Some(HostTime(0))
        );
    }
}
