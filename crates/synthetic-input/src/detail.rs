//! Analytic face and articulated hand fixtures, independent of body sampling/RNG.

use crate::motion::GroundTruth;
use mocap_core::{DETAIL_COUNT, DetailPoint, HAND_POINT_COUNT, HandSide, Joint, Pose3, Quat, Vec3};
use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;

/// Detail generation is additive by default. Explicitly opt into rotating body
/// face joints when testing the coarse head-orientation fallback.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct DetailConfig {
    pub enabled: bool,
    pub animate_body_head: bool,
}

impl Default for DetailConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            animate_body_head: false,
        }
    }
}

/// Exact world-space detail geometry. The head uses tracker local axes.
#[derive(Debug, Clone, PartialEq)]
pub struct DetailTruth {
    pub head: Pose3,
    pub hands: [[Vec3; HAND_POINT_COUNT]; 2],
    pub points: [Vec3; DETAIL_COUNT],
}

/// Canonical face in metres about the ear midpoint. +X is anatomical right,
/// +Y up, +Z backward. This fixture is intentionally a generic face model.
pub fn canonical_face() -> [(DetailPoint, Vec3); 9] {
    let xyz = [
        [-0.018, 0.008, -0.075],
        [-0.046, 0.008, -0.070],
        [0.018, 0.008, -0.075],
        [0.046, 0.008, -0.070],
        [-0.030, -0.052, -0.078],
        [0.030, -0.052, -0.078],
        [0.0, 0.008, -0.082],
        [0.0, -0.025, -0.108],
        [0.0, -0.100, -0.060],
    ];
    std::array::from_fn(|i| (DetailPoint::FACE[i], Vec3::from(xyz[i])))
}

/// Yaw/pitch/roll sinusoidal sweeps bounded by +/-60/30/20 degrees.
pub fn head_rotation(time_s: f64) -> Quat {
    let t = time_s.max(0.0);
    let yaw = 60f64.to_radians() * (TAU * t / 8.0).sin();
    let pitch = 30f64.to_radians() * (TAU * t / 6.0).sin();
    let roll = 20f64.to_radians() * (TAU * t / 10.0).sin();
    Quat::from_axis_angle(&Vec3::y_axis(), yaw)
        * Quat::from_axis_angle(&Vec3::x_axis(), pitch)
        * Quat::from_axis_angle(&Vec3::z_axis(), roll)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HandGesture {
    Open,
    Fist,
    Point,
}

impl HandGesture {
    /// Thumb, index, middle, ring, little curl (0 open, 1 closed).
    pub fn curls(self) -> [f64; 5] {
        match self {
            Self::Open => [0.0; 5],
            Self::Fist => [1.0; 5],
            Self::Point => [0.65, 0.0, 1.0, 1.0, 1.0],
        }
    }
}

/// Continuous open -> fist -> pointing -> open cycle, offset per hand.
pub fn hand_curls(time_s: f64, side: HandSide) -> [f64; 5] {
    let phase = (time_s.max(0.0) / 4.0 + side.index() as f64 * 0.5).rem_euclid(3.0);
    let gestures = [HandGesture::Open, HandGesture::Fist, HandGesture::Point];
    let index = phase.floor() as usize;
    let f = phase.fract();
    let blend = f * f * (3.0 - 2.0 * f);
    let a = gestures[index].curls();
    let b = gestures[(index + 1) % 3].curls();
    std::array::from_fn(|i| a[i] + (b[i] - a[i]) * blend)
}

/// Articulated 21-point hand at a world wrist pose. Local fingers extend -Y,
/// palm faces -Z, and curl toward -Z. +X is the person's right: the left thumb
/// is on -X and the right thumb on +X. Every finger link keeps constant length.
///
/// Each curl scales flexions of 0.9/0.9/0.55 radians: the first is relative to
/// the digit's open direction, the others are between successive links. The
/// thumb has a fixed 0.65 radian spread; opposition and palm cupping are omitted.
/// This analytic fixture has no dependency on the hand estimator.
pub fn hand_points(side: HandSide, curls: [f64; 5], wrist: Pose3) -> [Vec3; HAND_POINT_COUNT] {
    let sign = if side == HandSide::Left { -1.0 } else { 1.0 };
    let mut local = [Vec3::zeros(); HAND_POINT_COUNT];
    let bases = [
        [0.030, -0.025, 0.0],
        [0.024, -0.075, 0.0],
        [0.004, -0.082, 0.0],
        [-0.017, -0.077, 0.0],
        [-0.035, -0.064, 0.0],
    ];
    let lengths = [
        [0.032, 0.025, 0.022],
        [0.040, 0.025, 0.020],
        [0.044, 0.028, 0.022],
        [0.041, 0.026, 0.021],
        [0.032, 0.020, 0.018],
    ];
    for finger in 0..5 {
        let base = 1 + finger * 4;
        local[base] = Vec3::new(sign * bases[finger][0], bases[finger][1], 0.0);
        let curl = curls[finger].clamp(0.0, 1.0);
        let spread = if finger == 0 { sign * 0.65 } else { 0.0 };
        for link in 0..3 {
            let angle = curl * [0.9, 1.8, 2.35][link];
            let direction = Quat::from_axis_angle(&Vec3::z_axis(), spread)
                * Quat::from_axis_angle(&Vec3::x_axis(), angle)
                * -Vec3::y();
            local[base + link + 1] = local[base + link] + direction * lengths[finger][link];
        }
    }
    local.map(|point| wrist.position + wrist.rotation * point)
}

impl DetailConfig {
    /// Rebuild details after modifying the body's positions/heading (e.g. demo).
    pub fn apply(self, truth: &mut GroundTruth) {
        if !self.enabled {
            truth.details = None;
            return;
        }
        let t = truth.time.as_secs_f64();
        let heading = truth.trackers[0].pose.rotation;
        let origin =
            (truth.joints[Joint::LeftEar.index()] + truth.joints[Joint::RightEar.index()]) * 0.5;
        // The canonical model represents Skeleton's nominal 1.75 m subject.
        // Use body geometry before animating it so repeated apply stays stable.
        let face_scale =
            (truth.joints[Joint::RightEar.index()] - truth.joints[Joint::LeftEar.index()]).norm()
                / 0.1575;
        let head = Pose3 {
            position: origin,
            rotation: heading * head_rotation(t),
        };
        let mut points = [Vec3::zeros(); DETAIL_COUNT];
        for (point, local) in canonical_face() {
            points[point.index()] = origin + head.rotation * (local * face_scale);
        }
        let hands = std::array::from_fn(|i| {
            let side = HandSide::BOTH[i];
            let (elbow, wrist) = if i == 0 {
                (Joint::LeftElbow, Joint::LeftWrist)
            } else {
                (Joint::RightElbow, Joint::RightWrist)
            };
            let forearm = truth.joints[wrist.index()] - truth.joints[elbow.index()];
            // Skeleton's nominal elbow->wrist vector is (0.020,-0.145,-0.015)*1.75.
            let hand_scale = forearm.norm() / (Vec3::new(0.020, -0.145, -0.015).norm() * 1.75);
            let base = Quat::rotation_between(&-Vec3::y(), &forearm).unwrap_or(heading);
            let rotation = base
                * Quat::from_euler_angles(
                    0.4 * (TAU * t / 7.0 + i as f64).sin(),
                    0.7 * (TAU * t / 9.0 + i as f64).sin(),
                    0.0,
                );
            let wrist_position = truth.joints[wrist.index()];
            let hand = hand_points(
                side,
                hand_curls(t, side),
                Pose3 {
                    position: wrist_position,
                    rotation,
                },
            )
            .map(|point| wrist_position + (point - wrist_position) * hand_scale);
            for (j, position) in hand.iter().enumerate() {
                points[DetailPoint::hand(side, j).unwrap().index()] = *position;
            }
            hand
        });
        if self.animate_body_head {
            for (joint, local) in [
                (Joint::Nose, Vec3::new(0.0, -0.025, -0.108)),
                (Joint::LeftEye, Vec3::new(-0.032, 0.008, -0.0725)),
                (Joint::RightEye, Vec3::new(0.032, 0.008, -0.0725)),
                (Joint::LeftEar, Vec3::new(-0.07875, 0.0, 0.0)),
                (Joint::RightEar, Vec3::new(0.07875, 0.0, 0.0)),
            ] {
                truth.joints[joint.index()] = origin + head.rotation * (local * face_scale);
            }
        }
        truth.details = Some(DetailTruth {
            head,
            hands,
            points,
        });
    }
}
