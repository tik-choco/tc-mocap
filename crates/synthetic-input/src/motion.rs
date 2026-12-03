//! Analytic motion scripts, independent of sampling rate.

use crate::{
    ConfigError, bounded,
    skeleton::{Skeleton, sole_min_y},
};
use mocap_core::{
    HostTime, JOINT_COUNT, Quat, TrackerPose, TrackerRole, TrackingMode, TrackingQuality, Vec3,
};
use serde::{Deserialize, Serialize};
use std::f64::consts::{PI, TAU};

/// Anatomical foot selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Foot {
    Left,
    Right,
}

impl Foot {
    pub(crate) fn index(self) -> usize {
        if self == Self::Left { 0 } else { 1 }
    }
}

/// A script evaluated at seconds from the scenario origin.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Motion {
    #[default]
    Stand,
    /// Static seated posture: lowered pelvis and feet forward, no chair geometry.
    Seated,
    WalkInPlace {
        cycle_s: f64,
        lift_m: f64,
    },
    /// Constant-velocity path; stance feet remain at fixed world positions.
    WalkPath {
        velocity_m_s: Vec3,
        cycle_s: f64,
        lift_m: f64,
    },
    /// A single step forwards, with a stable stance foot.
    Step {
        foot: Foot,
        start_s: f64,
        duration_s: f64,
        distance_m: f64,
        lift_m: f64,
    },
    FootLift {
        foot: Foot,
        start_s: f64,
        rise_s: f64,
        hold_s: f64,
        lower_s: f64,
        height_m: f64,
    },
    Jump {
        start_s: f64,
        duration_s: f64,
        height_m: f64,
    },
    Turn {
        yaw_rad_s: f64,
    },
    Crouch {
        depth_m: f64,
        cycle_s: f64,
    },
    Kick {
        foot: Foot,
        start_s: f64,
        duration_s: f64,
        reach_m: f64,
    },
}

/// Exact joint, tracker and sole-contact truth at a requested time.
#[derive(Debug, Clone, PartialEq)]
pub struct GroundTruth {
    pub details: Option<crate::detail::DetailTruth>,
    pub time: HostTime,
    pub joints: [Vec3; JOINT_COUNT],
    /// Pelvis, left ankle and right ankle in that order.
    pub trackers: [TrackerPose; 3],
    pub contact: [bool; 2],
}

impl Motion {
    /// Reject invalid durations and amplitudes before replay.
    pub fn validate(&self, skeleton: &Skeleton) -> Result<(), ConfigError> {
        let height = skeleton.height_m;
        let positive = |v| bounded(v, 0.001, 3600.0);
        let start = |v| bounded(v, 0.0, 86400.0);
        let lift = |v| bounded(v, 0.0, height * 0.25);
        let ok = match self {
            Self::Stand | Self::Seated => true,
            Self::WalkInPlace { cycle_s, lift_m } => positive(*cycle_s) && lift(*lift_m),
            Self::WalkPath {
                velocity_m_s,
                cycle_s,
                lift_m,
            } => {
                positive(*cycle_s)
                    && lift(*lift_m)
                    && velocity_m_s.iter().all(|v| v.is_finite())
                    && velocity_m_s.y == 0.0
                    && velocity_m_s.norm() * cycle_s <= height * 0.3
            }
            Self::Step {
                start_s,
                duration_s,
                distance_m,
                lift_m,
                ..
            } => {
                start(*start_s)
                    && positive(*duration_s)
                    && bounded(*distance_m, -height * 0.3, height * 0.3)
                    && lift(*lift_m)
            }
            Self::FootLift {
                start_s,
                rise_s,
                hold_s,
                lower_s,
                height_m,
                ..
            } => {
                start(*start_s)
                    && positive(*rise_s)
                    && bounded(*hold_s, 0.0, 3600.0)
                    && positive(*lower_s)
                    && lift(*height_m)
            }
            Self::Jump {
                start_s,
                duration_s,
                height_m,
            } => start(*start_s) && positive(*duration_s) && lift(*height_m),
            Self::Turn { yaw_rad_s } => bounded(*yaw_rad_s, -TAU, TAU),
            Self::Crouch { depth_m, cycle_s } => {
                bounded(*depth_m, 0.0, height * 0.25) && positive(*cycle_s)
            }
            Self::Kick {
                start_s,
                duration_s,
                reach_m,
                ..
            } => start(*start_s) && positive(*duration_s) && bounded(*reach_m, 0.0, height * 0.3),
        };
        if ok {
            Ok(())
        } else {
            Err(ConfigError("invalid motion parameters"))
        }
    }

    /// Sample at any finite time; negative time is the initial standing pose.
    pub fn sample(&self, skeleton: &Skeleton, time_s: f64) -> GroundTruth {
        let t = time_s.max(0.0);
        let mut pelvis = skeleton.pelvis();
        let mut feet = skeleton.feet();
        match self {
            Self::Stand => {}
            Self::WalkInPlace { cycle_s, lift_m }
            | Self::WalkPath {
                cycle_s, lift_m, ..
            } => {
                let velocity = match self {
                    Self::WalkPath { velocity_m_s, .. } => *velocity_m_s,
                    _ => Vec3::zeros(),
                };
                let heading = if velocity.norm_squared() > 0.0 {
                    Quat::from_axis_angle(&Vec3::y_axis(), (-velocity.x).atan2(-velocity.z))
                } else {
                    Quat::identity()
                };
                pelvis.rotation = heading;
                pelvis.position += velocity * t;
                // Lower the pelvis slightly so the stride remains within leg reach.
                pelvis.position.y -= velocity.norm() * cycle_s * 0.12;
                for (i, foot) in feet.iter_mut().enumerate() {
                    let phase = t / cycle_s + i as f64 * 0.5;
                    let n = phase.floor();
                    let p = phase - n;
                    let swing = ((p - 0.5) * 2.0).clamp(0.0, 1.0);
                    let progress = smooth(swing);
                    let anchor_time = (n - i as f64 * 0.5) * cycle_s;
                    let foot_base = heading * foot.position;
                    foot.position = foot_base + velocity * (anchor_time + progress * cycle_s);
                    foot.position.y += lift_m * (PI * swing).sin();
                    let pitch = if *lift_m > 0.0 {
                        -0.25 * (TAU * swing).sin()
                    } else {
                        0.0
                    };
                    foot.rotation = heading * Quat::from_axis_angle(&Vec3::x_axis(), pitch);
                }
            }
            Self::Step {
                foot,
                start_s,
                duration_s,
                distance_m,
                lift_m,
            } => {
                let p = ((t - start_s) / duration_s).clamp(0.0, 1.0);
                let i = foot.index();
                feet[i].position.z -= distance_m * smooth(p);
                feet[i].position.y += lift_m * (PI * p).sin();
                pelvis.position.y -= distance_m.abs() * 0.15 * smooth(p);
                pelvis.position.z -= distance_m * 0.5 * smooth(p);
            }
            Self::FootLift {
                foot,
                start_s,
                rise_s,
                hold_s,
                lower_s,
                height_m,
            } => {
                let elapsed = t - start_s;
                let amount = if elapsed < 0.0 {
                    0.0
                } else if elapsed < *rise_s {
                    smooth(elapsed / rise_s)
                } else if elapsed < rise_s + hold_s {
                    1.0
                } else {
                    1.0 - smooth(((elapsed - rise_s - hold_s) / lower_s).clamp(0.0, 1.0))
                };
                feet[foot.index()].position.y += amount * height_m;
            }
            Self::Jump {
                start_s,
                duration_s,
                height_m,
            } => {
                let p = ((t - start_s) / duration_s).clamp(0.0, 1.0);
                let elevation = height_m * 4.0 * p * (1.0 - p);
                pelvis.position.y += elevation;
                for foot in &mut feet {
                    foot.position.y += elevation;
                }
            }
            Self::Turn { yaw_rad_s } => {
                let rotation = Quat::from_axis_angle(&Vec3::y_axis(), yaw_rad_s * t);
                pelvis.rotation = rotation;
                for foot in &mut feet {
                    foot.position = rotation * foot.position;
                    foot.rotation = rotation;
                }
                // The soles touch the floor but slide during this simple yaw script.
            }
            Self::Crouch { depth_m, cycle_s } => {
                pelvis.position.y -= depth_m * (1.0 - (TAU * t / cycle_s).cos()) * 0.5;
                pelvis.position.z += depth_m * 0.2 * (1.0 - (TAU * t / cycle_s).cos()) * 0.5;
            }
            Self::Seated => {
                pelvis.position.y -= 0.23 * skeleton.height_m;
                for foot in &mut feet {
                    foot.position.z -= 0.23 * skeleton.height_m;
                }
            }
            Self::Kick {
                foot,
                start_s,
                duration_s,
                reach_m,
            } => {
                let p = ((t - start_s) / duration_s).clamp(0.0, 1.0);
                let amount = (PI * p).sin();
                let i = foot.index();
                feet[i].position.z -= reach_m * amount;
                feet[i].position.y += reach_m * 0.75 * amount;
                feet[i].rotation = Quat::from_axis_angle(&Vec3::x_axis(), -0.65 * amount);
            }
        }
        // Rotating a lifted foot needs extra ankle clearance for its lowest sole point.
        for foot in &mut feet {
            foot.position.y +=
                (-sole_min_y(skeleton.height_m, foot.rotation) - 0.04 * skeleton.height_m).max(0.0);
        }
        let contact = feet.map(|foot| {
            (foot.position.y + sole_min_y(skeleton.height_m, foot.rotation)).abs() < 1e-9
        });
        let joints = skeleton.articulate(pelvis, feet);
        let time = HostTime::from_secs_f64(time_s);
        let roles = [
            TrackerRole::Hip,
            TrackerRole::LeftFoot,
            TrackerRole::RightFoot,
        ];
        let poses = [pelvis, feet[0], feet[1]];
        let trackers = std::array::from_fn(|i| TrackerPose {
            role: roles[i],
            pose: poses[i],
            quality: TrackingQuality::Good,
            mode: TrackingMode::MultiView,
            rotation_quality: TrackingQuality::Good,
            time,
            observation_age_s: 0.0,
        });
        let mut truth = GroundTruth {
            details: None,
            time,
            joints,
            trackers,
            contact,
        };
        crate::detail::DetailConfig::default().apply(&mut truth);
        truth
    }
}

fn smooth(p: f64) -> f64 {
    p * p * (3.0 - 2.0 * p)
}
