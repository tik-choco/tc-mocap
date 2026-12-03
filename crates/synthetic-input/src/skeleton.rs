//! Scaled anatomy and exact two-bone leg kinematics.

use crate::{ConfigError, bounded};
use mocap_core::{JOINT_COUNT, Joint, Pose3, Quat, Vec3};
use serde::{Deserialize, Serialize};

/// A neutral human scaled by total height in metres.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Skeleton {
    pub height_m: f64,
}

impl Default for Skeleton {
    fn default() -> Self {
        Self { height_m: 1.75 }
    }
}

impl Skeleton {
    /// Build plausible adult or child proportions.
    pub fn new(height_m: f64) -> Result<Self, ConfigError> {
        let skeleton = Self { height_m };
        skeleton.validate()?;
        Ok(skeleton)
    }

    /// Check the supported fixture height range.
    pub fn validate(&self) -> Result<(), ConfigError> {
        if !bounded(self.height_m, 0.6, 2.5) {
            return Err(ConfigError("height_m must be finite and in 0.6..=2.5"));
        }
        Ok(())
    }

    /// Standing ankle origins; heel and toe points lie on the floor.
    pub fn feet(&self) -> [Pose3; 2] {
        [-1.0, 1.0].map(|side| Pose3 {
            position: Vec3::new(side * 0.07, 0.04, 0.0) * self.height_m,
            rotation: Quat::identity(),
        })
    }

    /// Standing pelvis origin, midway between the hip joints.
    pub fn pelvis(&self) -> Pose3 {
        Pose3 {
            position: Vec3::new(0.0, 0.53 * self.height_m, 0.0),
            rotation: Quat::identity(),
        }
    }

    /// Generate all semantic joints from pelvis and ankle poses.
    pub fn articulate(&self, pelvis: Pose3, feet: [Pose3; 2]) -> [Vec3; JOINT_COUNT] {
        let h = self.height_m;
        let mut joints = [Vec3::zeros(); JOINT_COUNT];
        let mut set = |joint: Joint, local: Vec3| {
            joints[joint.index()] = pelvis.position + pelvis.rotation * (local * h);
        };
        set(Joint::Nose, Vec3::new(0.0, 0.405, -0.055));
        for (i, side) in [-1.0, 1.0].into_iter().enumerate() {
            let ids = if i == 0 {
                [
                    Joint::LeftEye,
                    Joint::LeftEar,
                    Joint::LeftShoulder,
                    Joint::LeftElbow,
                    Joint::LeftWrist,
                    Joint::LeftHip,
                ]
            } else {
                [
                    Joint::RightEye,
                    Joint::RightEar,
                    Joint::RightShoulder,
                    Joint::RightElbow,
                    Joint::RightWrist,
                    Joint::RightHip,
                ]
            };
            for (id, local) in ids.into_iter().zip([
                Vec3::new(side * 0.018, 0.42, -0.05),
                Vec3::new(side * 0.045, 0.42, 0.0),
                Vec3::new(side * 0.115, 0.29, 0.0),
                Vec3::new(side * 0.15, 0.135, -0.015),
                Vec3::new(side * 0.17, -0.01, -0.03),
                Vec3::new(side * 0.07, 0.0, 0.0),
            ]) {
                set(id, local);
            }
        }
        for (i, side) in [-1.0, 1.0].into_iter().enumerate() {
            let ids = if i == 0 {
                [
                    Joint::LeftHip,
                    Joint::LeftKnee,
                    Joint::LeftAnkle,
                    Joint::LeftBigToe,
                    Joint::LeftSmallToe,
                    Joint::LeftHeel,
                    Joint::LeftFootTip,
                ]
            } else {
                [
                    Joint::RightHip,
                    Joint::RightKnee,
                    Joint::RightAnkle,
                    Joint::RightBigToe,
                    Joint::RightSmallToe,
                    Joint::RightHeel,
                    Joint::RightFootTip,
                ]
            };
            let foot = feet[i];
            let hip = joints[ids[0].index()];
            joints[ids[1].index()] = knee(hip, foot.position, pelvis.rotation, 0.255 * h);
            joints[ids[2].index()] = foot.position;
            for (id, local) in ids[3..].iter().zip([
                Vec3::new(-side * 0.018, -0.04, -0.10),
                Vec3::new(side * 0.018, -0.04, -0.085),
                Vec3::new(0.0, -0.04, 0.04),
                Vec3::new(0.0, -0.04, -0.115),
            ]) {
                joints[id.index()] = foot.position + foot.rotation * (local * h);
            }
        }
        joints
    }
}

fn knee(hip: Vec3, ankle: Vec3, heading: Quat, length: f64) -> Vec3 {
    let delta = ankle - hip;
    let distance = delta.norm().max(1e-9);
    let axis = delta / distance;
    let forward = heading * Vec3::new(0.0, 0.0, -1.0);
    let bend = forward - axis * forward.dot(&axis);
    let bend = if bend.norm_squared() > 1e-12 {
        bend.normalize()
    } else {
        heading * Vec3::x()
    };
    (hip + ankle) * 0.5 + bend * (length * length - (distance * 0.5).powi(2)).max(0.0).sqrt()
}

pub(crate) fn sole_min_y(height: f64, rotation: Quat) -> f64 {
    // Include both toe edges, heel and the semantic foot tip.
    [-0.115, -0.10, -0.085, 0.04]
        .into_iter()
        .flat_map(|z| [-0.018, 0.018].map(|x| (rotation * (Vec3::new(x, -0.04, z) * height)).y))
        .fold(f64::INFINITY, f64::min)
}
