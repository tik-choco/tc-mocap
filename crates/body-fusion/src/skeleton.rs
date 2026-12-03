use crate::{
    FusionConfig, JointPose,
    buffer::{BufferedFrame, seconds},
    temporal::JointFilter,
};
use mocap_core::{
    CameraModel, HostTime, JOINT_COUNT, Joint, Point3, Pose3, Quat, TrackerPose, TrackerRole,
    TrackingMode, TrackingQuality, Vec3,
};
use nalgebra::{Matrix3, Rotation3};

/// Contact hysteresis. Horizontal anchoring never changes the measured vertical height.
#[derive(Debug, Clone)]
pub struct ContactConfig {
    pub enter_height_m: f64,
    pub exit_height_m: f64,
    pub enter_speed_m_s: f64,
    pub exit_speed_m_s: f64,
    pub max_slide_m: f64,
    pub enter_duration_s: f64,
}
impl Default for ContactConfig {
    fn default() -> Self {
        Self {
            enter_height_m: 0.055,
            exit_height_m: 0.10,
            enter_speed_m_s: 0.18,
            exit_speed_m_s: 0.65,
            max_slide_m: 0.02,
            enter_duration_s: 0.08,
        }
    }
}
impl ContactConfig {
    fn sanitized(&self) -> Self {
        let mut c = self.clone();
        let d = Self::default();
        macro_rules! positive { ($($field:ident),*) => {$(
            if !c.$field.is_finite() || c.$field <= 0.0 { c.$field = d.$field; }
        )*}; }
        positive!(
            enter_height_m,
            exit_height_m,
            enter_speed_m_s,
            exit_speed_m_s,
            max_slide_m,
            enter_duration_s
        );
        c.exit_height_m = c.exit_height_m.max(c.enter_height_m);
        c.exit_speed_m_s = c.exit_speed_m_s.max(c.enter_speed_m_s);
        c
    }
}

/// Running median lengths; None means not enough trustworthy observations yet.
#[derive(Debug, Clone, Copy)]
pub struct BoneLengths {
    pub thigh: [Option<f64>; 2],
    pub shank: [Option<f64>; 2],
    pub foot: [Option<f64>; 2],
}
#[derive(Default)]
struct RobustLength {
    samples: [f64; 9],
    count: usize,
    next: usize,
    last_time: Option<HostTime>,
}
impl RobustLength {
    fn median(&self) -> Option<f64> {
        if self.count < 3 {
            return None;
        }
        let mut values = self.samples;
        values[..self.count].sort_unstable_by(f64::total_cmp);
        Some(values[self.count / 2])
    }
    fn add(&mut self, length: f64, time: HostTime, range: (f64, f64)) {
        if self.last_time.is_some_and(|last| time <= last) || !(range.0..=range.1).contains(&length)
        {
            return;
        }
        if self.median().is_some_and(|m| (length - m).abs() > m * 0.25) {
            return;
        }
        self.samples[self.next] = length;
        self.next = (self.next + 1) % 9;
        self.count = (self.count + 1).min(9);
        self.last_time = Some(time);
    }
}

#[derive(Default)]
struct Contact {
    active: bool,
    anchor: Vec3,
    candidate_since: Option<HostTime>,
    previous: Option<(Vec3, HostTime)>,
    velocity: Vec3,
    released_at: Option<HostTime>,
}

#[derive(Default)]
pub(crate) struct Skeleton {
    lengths: [[RobustLength; 3]; 2],
    contact: [Contact; 2],
    rotations: [Quat; 3],
    rotation_filters: [RotationFilter; 2],
}

#[derive(Default)]
struct RotationFilter {
    previous: Option<(Quat, HostTime)>,
    filtered: Quat,
    angular_velocity: Vec3,
}
impl RotationFilter {
    fn update(&mut self, raw: Quat, time: HostTime, config: &FusionConfig) -> Quat {
        if let Some((previous, at)) = self.previous {
            let dt = seconds(time, at);
            if dt <= 0.0 {
                return self.filtered;
            }
            if dt <= config.degraded_after_s {
                // Spatial angular velocities share one world basis across frames.
                let derivative = (raw * previous.inverse()).scaled_axis() / dt;
                let gain = dt / (dt + 1.0 / std::f64::consts::TAU);
                self.angular_velocity += (derivative - self.angular_velocity) * gain;
                let cutoff = config.filter_min_cutoff_hz * 0.5
                    + config.filter_beta * 8.0 * self.angular_velocity.norm();
                let blend = dt / (dt + 1.0 / (std::f64::consts::TAU * cutoff));
                self.filtered = self.filtered.slerp(&raw, blend);
            } else {
                self.filtered = raw;
                self.angular_velocity = Vec3::zeros();
            }
        } else {
            self.filtered = raw;
        }
        self.previous = Some((raw, time));
        self.filtered
    }
}

const LEGS: [[Joint; 7]; 2] = [
    [
        Joint::LeftHip,
        Joint::LeftKnee,
        Joint::LeftAnkle,
        Joint::LeftHeel,
        Joint::LeftBigToe,
        Joint::LeftSmallToe,
        Joint::LeftFootTip,
    ],
    [
        Joint::RightHip,
        Joint::RightKnee,
        Joint::RightAnkle,
        Joint::RightHeel,
        Joint::RightBigToe,
        Joint::RightSmallToe,
        Joint::RightFootTip,
    ],
];
fn pos(joints: &[JointPose; JOINT_COUNT], joint: Joint) -> Option<Vec3> {
    joints[joint.index()].position
}
fn worse(a: TrackingQuality, b: TrackingQuality) -> TrackingQuality {
    match (a, b) {
        (TrackingQuality::Lost, _) | (_, TrackingQuality::Lost) => TrackingQuality::Lost,
        (TrackingQuality::Degraded, _) | (_, TrackingQuality::Degraded) => {
            TrackingQuality::Degraded
        }
        _ => TrackingQuality::Good,
    }
}
fn toe_center(joints: &[JointPose; JOINT_COUNT], leg: &[Joint; 7]) -> Option<Vec3> {
    let mut total = Vec3::zeros();
    let mut n = 0;
    for j in &leg[4..] {
        if let Some(p) = pos(joints, *j) {
            total += p;
            n += 1;
        }
    }
    if n == 0 {
        None
    } else {
        Some(total / f64::from(n))
    }
}

impl Skeleton {
    pub fn lengths(&self) -> BoneLengths {
        BoneLengths {
            thigh: std::array::from_fn(|i| self.lengths[i][0].median()),
            shank: std::array::from_fn(|i| self.lengths[i][1].median()),
            foot: std::array::from_fn(|i| self.lengths[i][2].median()),
        }
    }
    pub fn contacts(&self) -> [bool; 2] {
        self.contact.each_ref().map(|c| c.active)
    }
    pub fn depth_prior(&self, joint: Joint, joints: &[JointPose; JOINT_COUNT]) -> Option<Vec3> {
        for (side, leg) in LEGS.iter().enumerate() {
            let (parent, length) = if joint == leg[1] {
                (leg[0], self.lengths[side][0].median())
            } else if joint == leg[2] {
                (leg[1], self.lengths[side][1].median())
            } else {
                continue;
            };
            return Some(pos(joints, parent)? - Vec3::y() * length?);
        }
        None
    }
    pub fn constrain(
        &mut self,
        joints: &mut [JointPose; JOINT_COUNT],
        evidence: &[JointPose; JOINT_COUNT],
        time: HostTime,
        config: &FusionConfig,
    ) {
        for (side, leg) in LEGS.iter().enumerate() {
            for segment in 0..2 {
                let (a, b) = (leg[segment], leg[segment + 1]);
                let (Some(pa), Some(pb)) = (pos(joints, a), pos(joints, b)) else {
                    continue;
                };
                let length = (pb - pa).norm();
                let quality = worse(joints[a.index()].quality, joints[b.index()].quality);
                if quality == TrackingQuality::Good {
                    let at = joints[a.index()]
                        .observation_time
                        .unwrap_or(time)
                        .min(joints[b.index()].observation_time.unwrap_or(time));
                    self.lengths[side][segment].add(length, at, (0.15, 0.8));
                }
                let target = self.lengths[side][segment]
                    .median()
                    .unwrap_or(length.clamp(0.15, 0.8));
                if length > 1e-8 && (length - target).abs() > target * 0.15 {
                    let correction = (pb - pa) * ((target / length - 1.0) * 0.5);
                    joints[b.index()].position = Some(pb + correction);
                    joints[b.index()].quality =
                        worse(joints[b.index()].quality, TrackingQuality::Degraded);
                    if b == leg[2] {
                        for j in &leg[3..] {
                            if let Some(p) = pos(joints, *j) {
                                joints[j.index()].position = Some(p + correction);
                            }
                        }
                    }
                }
            }
            // Very folded/collapsed knees are implausible: a soft geometric range gate.
            if let (Some(hip), Some(knee), Some(ankle)) = (
                pos(joints, leg[0]),
                pos(joints, leg[1]),
                pos(joints, leg[2]),
            ) {
                let a = hip - knee;
                let b = ankle - knee;
                if a.norm() > 1e-6
                    && b.norm() > 1e-6
                    && a.normalize().dot(&b.normalize()) > 12.0_f64.to_radians().cos()
                {
                    joints[leg[1].index()].position = Some(knee * 0.75 + (hip + ankle) * 0.125);
                    joints[leg[1].index()].quality = TrackingQuality::Degraded;
                }
            }
            if let (Some(heel), Some(toe)) = (pos(joints, leg[3]), toe_center(joints, leg)) {
                let length = (toe - heel).norm();
                if leg[3..]
                    .iter()
                    .filter(|j| pos(joints, **j).is_some())
                    .all(|j| joints[j.index()].quality == TrackingQuality::Good)
                {
                    let at = leg[3..]
                        .iter()
                        .filter(|j| pos(joints, **j).is_some())
                        .filter_map(|j| joints[j.index()].observation_time)
                        .min()
                        .unwrap_or(time);
                    self.lengths[side][2].add(length, at, (0.08, 0.4));
                }
                if let Some(target) = self.lengths[side][2].median()
                    && length > 1e-8
                    && (length - target).abs() > target * 0.2
                {
                    let correction = (toe - heel) * ((target / length - 1.0) * 0.5);
                    for j in &leg[4..] {
                        if let Some(p) = pos(joints, *j) {
                            joints[j.index()].position = Some(p + correction);
                            joints[j.index()].quality =
                                worse(joints[j.index()].quality, TrackingQuality::Degraded);
                        }
                    }
                }
            }
            self.bound_floor_prediction(leg, joints, evidence, config);
            self.anchor_contact(side, leg, joints, evidence, time, config);
        }
    }

    // A unilateral floor constraint only bounds extrapolation near observed
    // contact. It does not flatten a measured foot, lift an airborne foot, or
    // replace noisy measurements with an assumed floor plane.
    fn bound_floor_prediction(
        &self,
        leg: &[Joint; 7],
        joints: &mut [JointPose; JOINT_COUNT],
        evidence: &[JointPose; JOINT_COUNT],
        config: &FusionConfig,
    ) {
        let thresholds = config.contact.sanitized();
        let (Some(hip), Some(ankle)) = (pos(evidence, leg[0]), pos(evidence, leg[2])) else {
            return;
        };
        if hip.y - ankle.y < 0.4 {
            return;
        }
        let mut observed_min = f64::INFINITY;
        let mut predicted_min = f64::INFINITY;
        let mut count = 0;
        for j in &leg[3..] {
            if let (Some(observed), Some(predicted)) = (pos(evidence, *j), pos(joints, *j)) {
                if evidence[j.index()].quality != TrackingQuality::Good {
                    return;
                }
                observed_min = observed_min.min(observed.y);
                predicted_min = predicted_min.min(predicted.y);
                count += 1;
            }
        }
        if count < 3 || (observed_min - config.floor_y).abs() > thresholds.enter_height_m {
            return;
        }
        let correction = observed_min.min(config.floor_y) - predicted_min;
        if correction > 0.0 {
            let (
                Some(observed_heel),
                Some(observed_toe),
                Some(predicted_heel),
                Some(predicted_toe),
            ) = (
                pos(evidence, leg[3]),
                toe_center(evidence, leg),
                pos(joints, leg[3]),
                toe_center(joints, leg),
            )
            else {
                return;
            };
            let observed_centre = (observed_heel + observed_toe) * 0.5;
            let predicted_centre = (predicted_heel + predicted_toe) * 0.5;
            // At a floor impact, independent point extrapolation is no longer a
            // rigid foot. Retain its last measured shape, discard the penetrating
            // angular extrapolation, and preserve the horizontal centre motion.
            let centre = Vec3::new(
                predicted_centre.x,
                observed_centre.y + (config.floor_y - observed_min).min(0.0),
                predicted_centre.z,
            );
            for j in &leg[2..] {
                if let Some(p) = pos(evidence, *j) {
                    joints[j.index()].position = Some(centre + p - observed_centre);
                }
            }
        }
    }

    fn anchor_contact(
        &mut self,
        side: usize,
        leg: &[Joint; 7],
        joints: &mut [JointPose; JOINT_COUNT],
        evidence: &[JointPose; JOINT_COUNT],
        time: HostTime,
        config: &FusionConfig,
    ) {
        let c = &mut self.contact[side];
        let thresholds = config.contact.sanitized();
        let Some(heel) = pos(evidence, leg[3]) else {
            c.active = false;
            c.candidate_since = None;
            c.previous = None;
            return;
        };
        let observed_at = evidence[leg[3].index()].observation_time.unwrap_or(time);
        if c.previous.is_none_or(|(_, at)| observed_at > at) {
            c.velocity = c.previous.map_or(Vec3::zeros(), |(old, at)| {
                let dt = seconds(observed_at, at);
                if dt > 1e-6 && dt <= config.degraded_after_s {
                    let gain = dt / (dt + 1.0 / (std::f64::consts::TAU * 4.0));
                    c.velocity + ((heel - old) / dt - c.velocity) * gain
                } else {
                    Vec3::zeros()
                }
            });
            c.previous = Some((heel, observed_at));
        }
        let velocity = c.velocity;
        let seated = match (pos(evidence, leg[0]), pos(evidence, leg[2])) {
            (Some(hip), Some(ankle)) => (hip.y - ankle.y) < 0.4,
            _ => true,
        };
        let reliable = evidence[leg[3].index()].quality == TrackingQuality::Good
            && evidence[leg[2].index()].quality == TrackingQuality::Good
            && seconds(time, observed_at).abs() <= config.degraded_after_s;
        let height = heel.y - config.floor_y;
        let horizontal = |v: Vec3| (v.x * v.x + v.z * v.z).sqrt();
        let release = !reliable
            || seated
            || height > thresholds.exit_height_m
            || height < -thresholds.exit_height_m
            || velocity.norm() > thresholds.exit_speed_m_s
            || velocity.y > thresholds.enter_speed_m_s
            || (c.active && heel.y - c.anchor.y > thresholds.max_slide_m)
            || (c.active && horizontal(heel - c.anchor) > thresholds.max_slide_m);
        if release {
            c.active = false;
            c.candidate_since = None;
            c.released_at = Some(observed_at);
            return;
        }
        if !c.active {
            if c.released_at
                .is_some_and(|at| seconds(observed_at, at) < config.degraded_after_s)
            {
                return;
            }
            if height.abs() <= thresholds.enter_height_m
                && velocity.norm()
                    < thresholds.enter_speed_m_s * if c.released_at.is_some() { 0.25 } else { 1.0 }
            {
                let since = *c.candidate_since.get_or_insert(observed_at);
                if seconds(observed_at, since) >= thresholds.enter_duration_s {
                    c.active = true;
                    c.anchor = heel;
                }
            } else {
                c.candidate_since = None;
            }
        }
        if c.active {
            let Some(output_heel) = pos(joints, leg[3]) else {
                return;
            };
            let correction = Vec3::new(c.anchor.x - output_heel.x, 0.0, c.anchor.z - output_heel.z);
            for j in &leg[2..] {
                if let Some(p) = pos(joints, *j) {
                    joints[j.index()].position = Some(p + correction);
                }
            }
        }
    }

    pub fn trackers(
        &mut self,
        joints: &[JointPose; JOINT_COUNT],
        time: HostTime,
        config: &FusionConfig,
        output: &mut Vec<TrackerPose>,
    ) {
        output.clear();
        let hip_ids = [Joint::LeftHip, Joint::RightHip];
        let hips = match (pos(joints, hip_ids[0]), pos(joints, hip_ids[1])) {
            (Some(left), Some(right)) => Some((left + right) * 0.5),
            _ => None,
        };
        let shoulders = match (
            pos(joints, Joint::LeftShoulder),
            pos(joints, Joint::RightShoulder),
        ) {
            (Some(l), Some(r)) => Some((l + r) * 0.5),
            _ => None,
        };
        let mut rotation_quality = TrackingQuality::Degraded;
        if let (Some(mid), Some(shoulder), Some(left), Some(right)) = (
            hips,
            shoulders,
            pos(joints, hip_ids[0]),
            pos(joints, hip_ids[1]),
        ) {
            // Tracker +X is anatomical right; identity faces -Z with +Y up.
            if let Some(q) = pelvis_rotation(right - left, shoulder - mid) {
                self.rotations[0] = q;
                rotation_quality = worse(
                    joints[Joint::LeftShoulder.index()].quality,
                    joints[Joint::RightShoulder.index()].quality,
                );
            }
        }
        let mut hip = make_tracker(
            TrackerRole::Hip,
            hips.map(|p| p + self.rotations[0] * config.hip_offset),
            self.rotations[0],
            rotation_quality,
            &hip_ids,
            joints,
            time,
        );
        for id in [Joint::LeftShoulder, Joint::RightShoulder] {
            if pos(joints, id).is_some() {
                hip.mode = crate::completion::worst_mode(hip.mode, joints[id.index()].mode);
                hip.quality = worse(hip.quality, joints[id.index()].quality);
                hip.rotation_quality = worse(hip.rotation_quality, joints[id.index()].quality);
            }
        }
        output.push(hip);
        for (side, leg) in LEGS.iter().enumerate() {
            let (q, rq) = foot_rotation(joints, leg, self.rotations[side + 1]);
            let observed_at = leg[3..]
                .iter()
                .filter_map(|j| joints[j.index()].observation_time)
                .min();
            let q = if rq == TrackingQuality::Good {
                observed_at.map_or(q, |at| self.rotation_filters[side].update(q, at, config))
            } else {
                q
            };
            self.rotations[side + 1] = q;
            let sole = pos(joints, leg[3]).zip(toe_center(joints, leg));
            let position = sole
                .map(|(heel, toe)| (heel + toe) * 0.5)
                .or_else(|| pos(joints, leg[2]));
            let ids = [if sole.is_some() { leg[3] } else { leg[2] }];
            let mut tracker = make_tracker(
                if side == 0 {
                    TrackerRole::LeftFoot
                } else {
                    TrackerRole::RightFoot
                },
                position,
                q,
                rq,
                &ids,
                joints,
                time,
            );
            // Every toe used in the centre must also contribute its quality/mode.
            for j in &leg[4..] {
                if sole.is_some() && pos(joints, *j).is_some() {
                    let evidence = &joints[j.index()];
                    tracker.quality = worse(tracker.quality, evidence.quality);
                    tracker.rotation_quality = worse(tracker.rotation_quality, evidence.quality);
                    tracker.mode = crate::completion::worst_mode(tracker.mode, evidence.mode);
                    if let Some(at) = evidence.observation_time {
                        tracker.observation_age_s = tracker
                            .observation_age_s
                            .min(seconds(time, at).max(0.0) as f32);
                    }
                }
            }
            output.push(tracker);
        }
        let chest_ids = [
            Joint::LeftShoulder,
            Joint::RightShoulder,
            Joint::LeftHip,
            Joint::RightHip,
        ];
        let chest_rotation = shoulders.zip(hips).and_then(|(s, h)| {
            pelvis_rotation(
                pos(joints, Joint::RightShoulder)? - pos(joints, Joint::LeftShoulder)?,
                s - h,
            )
        });
        output.push(make_tracker(
            TrackerRole::Chest,
            shoulders,
            chest_rotation.unwrap_or(self.rotations[0]),
            if chest_rotation.is_some() {
                TrackingQuality::Good
            } else {
                TrackingQuality::Degraded
            },
            &chest_ids,
            joints,
            time,
        ));
        for (role, ids) in [
            (
                TrackerRole::LeftKnee,
                [Joint::LeftHip, Joint::LeftKnee, Joint::LeftAnkle],
            ),
            (
                TrackerRole::RightKnee,
                [Joint::RightHip, Joint::RightKnee, Joint::RightAnkle],
            ),
            (
                TrackerRole::LeftElbow,
                [Joint::LeftShoulder, Joint::LeftElbow, Joint::LeftWrist],
            ),
            (
                TrackerRole::RightElbow,
                [Joint::RightShoulder, Joint::RightElbow, Joint::RightWrist],
            ),
        ] {
            let orientation_ids = if matches!(role, TrackerRole::LeftKnee | TrackerRole::RightKnee)
            {
                [Joint::LeftHip, Joint::RightHip]
            } else {
                [Joint::LeftShoulder, Joint::RightShoulder]
            };
            let right = pos(joints, orientation_ids[0])
                .zip(pos(joints, orientation_ids[1]))
                .map(|(l, r)| r - l);
            let rotation = match (
                pos(joints, ids[0]),
                pos(joints, ids[1]),
                pos(joints, ids[2]),
            ) {
                (Some(a), Some(b), Some(c)) => {
                    let x = right.unwrap_or(self.rotations[0] * Vec3::x());
                    pelvis_rotation(x, a - c).or_else(|| pelvis_rotation(x, a - b))
                }
                _ => None,
            };
            let mut tracker = make_tracker(
                role,
                pos(joints, ids[1]),
                rotation.unwrap_or(self.rotations[0]),
                TrackingQuality::Degraded,
                &ids,
                joints,
                time,
            );
            if right.is_some() {
                for id in orientation_ids {
                    let evidence = &joints[id.index()];
                    tracker.mode = crate::completion::worst_mode(tracker.mode, evidence.mode);
                    tracker.quality = worse(tracker.quality, evidence.quality);
                }
            }
            output.push(tracker);
        }
    }
}

fn make_tracker(
    role: TrackerRole,
    position: Option<Vec3>,
    rotation: Quat,
    rq: TrackingQuality,
    required: &[Joint],
    joints: &[JointPose; JOINT_COUNT],
    time: HostTime,
) -> TrackerPose {
    let quality = if position.is_none() {
        TrackingQuality::Lost
    } else {
        required.iter().fold(TrackingQuality::Good, |q, j| {
            worse(q, joints[j.index()].quality)
        })
    };
    let mode = required.iter().fold(TrackingMode::MultiView, |mode, j| {
        crate::completion::worst_mode(mode, joints[j.index()].mode)
    });
    let quality = if mode == TrackingMode::Inferred {
        worse(quality, TrackingQuality::Degraded)
    } else {
        quality
    };
    let newest = required
        .iter()
        .filter_map(|j| joints[j.index()].observation_time)
        .max();
    TrackerPose {
        role,
        pose: Pose3 {
            position: position.unwrap_or_else(Vec3::zeros),
            rotation,
        },
        quality,
        mode,
        rotation_quality: worse(rq, quality),
        time,
        observation_age_s: newest.map_or(f32::INFINITY, |at| seconds(time, at).max(0.0) as f32),
    }
}

fn pelvis_rotation(right: Vec3, up: Vec3) -> Option<Quat> {
    let x = right.try_normalize(1e-6)?;
    let z = x.cross(&up).try_normalize(1e-6)?;
    let y = z.cross(&x);
    Some(Quat::from_rotation_matrix(
        &Rotation3::from_matrix_unchecked(Matrix3::from_columns(&[x, y, z])),
    ))
}
fn orientation(forward: Vec3, up: Vec3) -> Option<Quat> {
    let z = -forward.try_normalize(1e-6)?;
    let x = up.cross(&z).try_normalize(1e-6)?;
    let y = z.cross(&x);
    Some(Quat::from_rotation_matrix(
        &Rotation3::from_matrix_unchecked(Matrix3::from_columns(&[x, y, z])),
    ))
}
fn foot_rotation(
    joints: &[JointPose; JOINT_COUNT],
    leg: &[Joint; 7],
    previous: Quat,
) -> (Quat, TrackingQuality) {
    let (Some(heel), Some(toe)) = (pos(joints, leg[3]), toe_center(joints, leg)) else {
        return (previous, TrackingQuality::Degraded);
    };
    let forward = toe - heel;
    let leg_up = match (pos(joints, leg[1]), pos(joints, leg[2])) {
        (Some(knee), Some(ankle)) => knee - ankle,
        _ => Vec3::y(),
    };
    if let (Some(big), Some(small)) = (pos(joints, leg[4]), pos(joints, leg[5])) {
        let width = small - big;
        let normal = forward.cross(&width);
        if normal.norm() > 1e-6 && normal.norm() > forward.norm() * width.norm() * 0.15 {
            // Both feet use the upward plane normal, despite opposite toe ordering.
            let sign = if normal.y.abs() > normal.norm() * 1e-6 {
                normal.y
            } else {
                normal.dot(&leg_up)
            };
            let up = if sign < 0.0 { -normal } else { normal };
            if let Some(q) = orientation(forward, up) {
                let quality = leg[3..6].iter().fold(TrackingQuality::Good, |q, j| {
                    worse(q, joints[j.index()].quality)
                });
                return (q, quality);
            }
        }
    }
    // Parallel transport the previous basis by the shortest forward-axis rotation.
    // Projection alone loses roll (or fails) when forward reaches the previous up.
    let Some(direction) = forward.try_normalize(1e-6) else {
        return (previous, TrackingQuality::Degraded);
    };
    let previous_up = previous * Vec3::y();
    let swing = Quat::rotation_between(&(previous * -Vec3::z()), &direction).unwrap_or_else(|| {
        Quat::from_axis_angle(
            &nalgebra::Unit::new_normalize(previous_up),
            std::f64::consts::PI,
        )
    });
    let up = swing * previous_up;
    (
        orientation(forward, up)
            .or_else(|| orientation(forward, leg_up))
            .unwrap_or(previous),
        TrackingQuality::Degraded,
    )
}

pub(crate) fn fix_leg_swap(
    frame: &mut BufferedFrame,
    camera: &CameraModel,
    filters: &[JointFilter; JOINT_COUNT],
    config: &FusionConfig,
) -> bool {
    let (mut original, mut swapped, mut count) = (0.0, 0.0, 0);
    for joint in LEGS[0] {
        let mirror = joint.mirrored();
        let (Some(a), Some(b)) = (frame.joints[joint.index()], frame.joints[mirror.index()]) else {
            continue;
        };
        let (Some(pa), Some(pb)) = (
            filters[joint.index()].predict(frame.time, config),
            filters[mirror.index()].predict(frame.time, config),
        ) else {
            continue;
        };
        let (Some(ua), Some(ub)) = (
            camera.project(&Point3::from(pa)),
            camera.project(&Point3::from(pb)),
        ) else {
            continue;
        };
        original += (a.pixel - ua).norm_squared() + (b.pixel - ub).norm_squared();
        swapped += (b.pixel - ua).norm_squared() + (a.pixel - ub).norm_squared();
        count += 2;
    }
    if count >= 4 && swapped < original * 0.45 && original - swapped > f64::from(count) * 16.0 {
        for joint in LEGS[0] {
            frame.joints.swap(joint.index(), joint.mirrored().index());
        }
        true
    } else {
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn collinear_joints(leg: &[Joint; 7], rotation: Quat) -> [JointPose; JOINT_COUNT] {
        let mut joints = crate::FusionOutput::default().joints;
        for (joint, local) in [
            (leg[1], Vec3::y() * 0.5),
            (leg[2], Vec3::y() * 0.1),
            (leg[3], Vec3::zeros()),
            (leg[4], -Vec3::z() * 0.2),
            (leg[5], -Vec3::z() * 0.2),
            (leg[6], -Vec3::z() * 0.2),
        ] {
            joints[joint.index()].position = Some(rotation * local);
            joints[joint.index()].quality = TrackingQuality::Good;
        }
        joints
    }

    #[test]
    fn collinear_roll_transport_handles_yaw_vertical_and_opposite_forward() {
        let previous = Quat::from_axis_angle(&Vec3::z_axis(), 0.35);
        for swing in [
            Quat::identity(),
            Quat::from_axis_angle(&Vec3::y_axis(), -std::f64::consts::FRAC_PI_2),
            Quat::from_axis_angle(
                &nalgebra::Unit::new_normalize(previous * Vec3::x()),
                std::f64::consts::FRAC_PI_2,
            ),
            Quat::from_axis_angle(
                &nalgebra::Unit::new_normalize(previous * Vec3::y()),
                std::f64::consts::PI,
            ),
        ] {
            let expected = swing * previous;
            for leg in &LEGS {
                let joints = collinear_joints(leg, expected);
                let (actual, quality) = foot_rotation(&joints, leg, previous);
                assert_eq!(quality, TrackingQuality::Degraded);
                assert!(actual.angle_to(&expected) < 1e-7);
                assert!((actual * -Vec3::z() - expected * -Vec3::z()).norm() < 1e-7);
            }
        }
    }

    #[test]
    fn zero_length_or_missing_foot_direction_holds_previous_rotation() {
        let previous = Quat::from_euler_angles(-0.3, 0.4, 0.2);
        for leg in &LEGS {
            let mut joints = collinear_joints(leg, previous);
            for j in &leg[4..] {
                joints[j.index()].position = Some(Vec3::zeros());
            }
            for missing in [false, true] {
                if missing {
                    joints[leg[3].index()].position = None;
                }
                let (actual, quality) = foot_rotation(&joints, leg, previous);
                assert_eq!(quality, TrackingQuality::Degraded);
                assert!(actual.angle_to(&previous) < 1e-9);
            }
        }
    }

    #[test]
    fn foot_uses_measured_sole_or_ankle_and_never_an_invented_origin() {
        let leg = &LEGS[0];
        for sole in [false, true] {
            let mut joints = collinear_joints(leg, Quat::identity());
            for j in &mut joints {
                j.mode = TrackingMode::MultiView;
                j.observation_time = Some(HostTime(0));
            }
            if sole {
                joints[leg[2].index()].position = None;
                joints[leg[2].index()].quality = TrackingQuality::Lost;
            } else {
                for id in &leg[3..] {
                    joints[id.index()].position = None;
                    joints[id.index()].quality = TrackingQuality::Lost;
                }
            }
            let mut trackers = Vec::with_capacity(8);
            let mut skeleton = Skeleton::default();
            skeleton.trackers(
                &joints,
                HostTime(0),
                &FusionConfig::default(),
                &mut trackers,
            );
            let foot = trackers
                .iter()
                .find(|t| t.role == TrackerRole::LeftFoot)
                .expect("slot");
            assert_ne!(foot.quality, TrackingQuality::Lost);
            assert_eq!(foot.mode, TrackingMode::MultiView);
            if !sole {
                assert_eq!(foot.pose.position, pos(&joints, leg[2]).expect("measured"));
            }
            for id in &leg[2..] {
                joints[id.index()].position = None;
                joints[id.index()].quality = TrackingQuality::Lost;
            }
            skeleton.trackers(
                &joints,
                HostTime(0),
                &FusionConfig::default(),
                &mut trackers,
            );
            assert_eq!(trackers[1].quality, TrackingQuality::Lost);
        }
    }

    #[test]
    fn chest_tracks_shoulders_independently_of_the_pelvis() {
        let rotation = Quat::from_axis_angle(&Vec3::y_axis(), 0.4);
        let mut joints = crate::FusionOutput::default().joints;
        for (id, p) in [
            (Joint::LeftHip, Vec3::new(-0.14, 0.92, 0.0)),
            (Joint::RightHip, Vec3::new(0.14, 0.92, 0.0)),
            (
                Joint::LeftShoulder,
                Vec3::y() * 1.4 + rotation * (-Vec3::x() * 0.2),
            ),
            (
                Joint::RightShoulder,
                Vec3::y() * 1.4 + rotation * (Vec3::x() * 0.2),
            ),
        ] {
            let j = &mut joints[id.index()];
            j.position = Some(p);
            j.mode = TrackingMode::MultiView;
            j.quality = TrackingQuality::Good;
            j.observation_time = Some(HostTime(0));
        }
        let mut trackers = Vec::with_capacity(8);
        Skeleton::default().trackers(
            &joints,
            HostTime(0),
            &FusionConfig::default(),
            &mut trackers,
        );
        assert!(trackers[0].pose.rotation.angle() < 1e-9);
        let chest = trackers
            .iter()
            .find(|t| t.role == TrackerRole::Chest)
            .expect("chest");
        assert!(chest.pose.rotation.angle_to(&rotation) < 1e-9);
    }

    #[test]
    fn foot_plane_points_up_for_both_toe_orders_even_with_a_leaning_shank() {
        let expected = Quat::from_euler_angles(-0.9, 0.0, 0.5);
        for (side, leg) in LEGS.iter().enumerate() {
            let mut joints = collinear_joints(leg, expected);
            let width = if side == 0 { 0.04 } else { -0.04 };
            joints[leg[4].index()].position = Some(expected * Vec3::new(width, 0.0, -0.2));
            joints[leg[5].index()].position = Some(expected * Vec3::new(-width, 0.0, -0.2));
            joints[leg[1].index()].position =
                Some(pos(&joints, leg[2]).expect("ankle") + Vec3::new(0.0, 0.1, 1.0));
            let (actual, quality) = foot_rotation(&joints, leg, Quat::identity());
            assert_eq!(quality, TrackingQuality::Good);
            assert!(actual.angle_to(&expected) < 1e-9);
            assert!((actual * Vec3::y()).y > 0.0);
        }
    }

    #[test]
    fn floor_impact_preserves_measured_shape_and_horizontal_prediction() {
        let leg = &LEGS[0];
        let mut evidence = collinear_joints(leg, Quat::identity());
        evidence[leg[0].index()].position = Some(Vec3::new(0.0, 1.0, 0.0));
        evidence[leg[4].index()].position = Some(Vec3::new(-0.04, 0.0, -0.2));
        evidence[leg[5].index()].position = Some(Vec3::new(0.04, 0.0, -0.2));
        let mut predicted = evidence;
        for (i, j) in leg[2..].iter().enumerate() {
            predicted[j.index()].position =
                pos(&evidence, *j).map(|p| p + Vec3::new(0.01, -0.03 - i as f64 * 0.004, 0.02));
        }
        let config = FusionConfig::default();
        Skeleton::default().bound_floor_prediction(leg, &mut predicted, &evidence, &config);
        for j in &leg[2..] {
            let expected = pos(&evidence, *j).expect("evidence") + Vec3::new(0.01, 0.0, 0.02);
            assert!((pos(&predicted, *j).expect("bounded") - expected).norm() < 1e-9);
        }
        for condition in ["airborne", "seated", "degraded", "wrong-floor"] {
            let mut raw = evidence;
            let mut config = config.clone();
            match condition {
                "airborne" => {
                    for j in &leg[2..] {
                        raw[j.index()].position = pos(&raw, *j).map(|p| p + Vec3::y() * 0.2);
                    }
                }
                "seated" => raw[leg[0].index()].position = Some(Vec3::new(0.0, 0.3, 0.0)),
                "degraded" => raw[leg[3].index()].quality = TrackingQuality::Degraded,
                _ => config.floor_y = -1.0,
            }
            let mut output = raw;
            for j in &leg[2..] {
                output[j.index()].position = pos(&raw, *j).map(|p| p - Vec3::y() * 0.04);
            }
            let before = output.each_ref().map(|j| j.position);
            Skeleton::default().bound_floor_prediction(leg, &mut output, &raw, &config);
            assert_eq!(before, output.each_ref().map(|j| j.position), "{condition}");
        }
    }

    #[test]
    fn rotation_smoothing_reduces_noise_tracks_motion_and_resets_after_a_gap() {
        let config = FusionConfig::default();
        let mut filter = RotationFilter::default();
        let mut total = 0.0;
        for frame in 0..120 {
            let raw = Quat::from_scaled_axis(Vec3::new(
                0.0,
                0.0,
                if frame % 2 == 0 { 0.12 } else { -0.12 },
            ));
            let q = filter.update(raw, HostTime::from_secs_f64(frame as f64 / 30.0), &config);
            if frame > 30 {
                total += q.angle();
            }
        }
        assert!(total / 89.0 < 0.06);
        let held = filter.filtered;
        assert_eq!(
            filter.update(
                Quat::identity(),
                HostTime::from_secs_f64(119.0 / 30.0),
                &config
            ),
            held
        );
        for angular_speed in [0.5, 3.0] {
            let mut filter = RotationFilter::default();
            for frame in 0..120 {
                let time = frame as f64 / 30.0;
                let raw = Quat::from_axis_angle(&Vec3::y_axis(), angular_speed * time);
                let q = filter.update(raw, HostTime::from_secs_f64(time), &config);
                if frame > 30 {
                    assert!(q.angle_to(&raw) < 0.07);
                }
            }
            let returned = Quat::from_axis_angle(&Vec3::x_axis(), 0.3);
            assert_eq!(
                filter.update(returned, HostTime::from_secs_f64(5.0), &config),
                returned
            );
        }
    }
}
