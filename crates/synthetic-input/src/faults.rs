//! Explicit temporal faults and unvalidated protocol fixtures.

use crate::{ConfigError, bounded, observe::ObservationPacket};
use mocap_core::{CameraKey, HostTime};
use serde::{Deserialize, Serialize};

/// Raw invalid-number mode; JSON describes it symbolically, never as a NaN literal.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum InvalidValues {
    Nan,
    OutOfRange,
}

/// Faults applied to one camera. Extrinsic rotation uses XYZ Euler radians.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum FaultKind {
    BadCalibration {
        translation_m: [f64; 3],
        rotation_rad: [f64; 3],
    },
    NonSynchronized {
        offset_s: f64,
    },
    MirrorPerson,
    SwapLeftRight,
    /// Omit only detailed face detections; coarse body face joints remain.
    FaceDropout,
    /// Relabel detailed hands without changing body wrist labels or geometry.
    SwapHands,
    CameraStall,
    Disconnect,
    DeviceLock,
    /// Once started, the new clock origin persists past the fault end.
    ClockReset,
    Flood {
        multiplier: u32,
    },
    Invalid {
        values: InvalidValues,
    },
}

/// Half-open fault interval [start, end); zero-length intervals are rejected.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Fault {
    pub camera: CameraKey,
    pub start_s: f64,
    pub end_s: f64,
    pub effect: FaultKind,
}

impl Fault {
    /// Check finite timings and fault amplitudes.
    pub fn validate(&self) -> Result<(), ConfigError> {
        if !bounded(self.start_s, 0.0, 86400.0)
            || !bounded(self.end_s, self.start_s, 86400.0)
            || self.end_s <= self.start_s
        {
            return Err(ConfigError("invalid fault interval"));
        }
        let valid = match &self.effect {
            FaultKind::BadCalibration {
                translation_m,
                rotation_rad,
            } => {
                translation_m.iter().all(|v| bounded(*v, -10.0, 10.0))
                    && rotation_rad
                        .iter()
                        .all(|v| bounded(*v, -std::f64::consts::TAU, std::f64::consts::TAU))
            }
            FaultKind::NonSynchronized { offset_s } => bounded(*offset_s, -10.0, 10.0),
            FaultKind::Flood { multiplier } => (2..=1000).contains(multiplier),
            _ => true,
        };
        if valid {
            Ok(())
        } else {
            Err(ConfigError("invalid fault parameters"))
        }
    }

    /// Whether the effect acts on an exposure at this time.
    pub fn active(&self, time: HostTime) -> bool {
        time >= HostTime::from_secs_f64(self.start_s) && time < HostTime::from_secs_f64(self.end_s)
    }
}

/// Replay transition at an exact host time.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FaultPhase {
    Started,
    Ended,
}

/// State-management notification, emitted even while a stream is stopped.
#[derive(Debug, Clone, PartialEq)]
pub struct FaultEvent {
    pub fault: Fault,
    pub phase: FaultPhase,
}

/// Numeric wire-like joint fields, deliberately unvalidated.
#[derive(Debug, Clone, PartialEq)]
pub struct RawJoint {
    pub joint: u32,
    pub u: f32,
    pub v: f32,
    pub score: f32,
    pub visibility: Option<f32>,
}

/// Raw protocol fixture kept separate from valid core observations.
#[derive(Debug, Clone, PartialEq)]
pub struct RawFrame {
    /// Valid metadata and truth; `joints` below replace its valid detections on the wire.
    pub metadata: ObservationPacket,
    pub joints: Vec<RawJoint>,
}

impl RawFrame {
    /// Build invalid fields even when all valid joints are absent.
    pub fn corrupt(packet: ObservationPacket, values: InvalidValues) -> Self {
        let mut joints: Vec<_> = packet
            .observation
            .joints
            .iter()
            .map(|j| RawJoint {
                joint: j.joint as u32,
                u: j.u,
                v: j.v,
                score: j.score,
                visibility: j.visibility,
            })
            .collect();
        if joints.is_empty() {
            joints.push(RawJoint {
                joint: 0,
                u: 0.0,
                v: 0.0,
                score: 1.0,
                visibility: Some(1.0),
            });
        }
        match values {
            InvalidValues::Nan => {
                joints[0].u = f32::NAN;
                joints[0].score = f32::NAN;
            }
            InvalidValues::OutOfRange => {
                joints[0].joint = u32::MAX;
                joints[0].u = -(packet.observation.image_size.width as f32) * 10.0;
                joints[0].v = packet.observation.image_size.height as f32 * 10.0;
                joints[0].score = 2.0;
                joints[0].visibility = Some(-1.0);
            }
        }
        Self {
            metadata: packet,
            joints,
        }
    }
}
