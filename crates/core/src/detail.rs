//! Face and hand detail keypoints (contract added 2026-11-14).
//!
//! Body joints stay in [`crate::Joint`]; finer points used for head orientation and
//! fingers live here so body fusion, calibration and OSC are unaffected when absent.
//! Left/right always name the person's anatomical side, never the viewer's.

use crate::{HostTime, Quat, TrackingMode, TrackingQuality, Vec3};
use serde::{Deserialize, Serialize};

/// Points per hand, in the shared MediaPipe / COCO-WholeBody hand order:
/// 0 wrist; thumb 1 CMC, 2 MCP, 3 IP, 4 tip; index 5 MCP, 6 PIP, 7 DIP, 8 tip;
/// middle 9..=12; ring 13..=16; little 17..=20 (each MCP, PIP, DIP, tip).
pub const HAND_POINT_COUNT: usize = 21;
/// Total detail point ids (`0..DETAIL_COUNT`).
pub const DETAIL_COUNT: usize = 51;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum HandSide {
    Left,
    Right,
}

impl HandSide {
    pub const BOTH: [HandSide; 2] = [HandSide::Left, HandSide::Right];
    pub fn index(self) -> usize {
        self as usize
    }
}

/// Detail keypoint id. Wire value (protobuf `Pose2DFrame.details[].joint`) is `self.0`.
/// - `0..=20`  left hand (see [`HAND_POINT_COUNT`] order)
/// - `21..=41` right hand
/// - `42..=50` face, see the associated constants
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(try_from = "u8", into = "u8")]
pub struct DetailPoint(u8);

impl DetailPoint {
    pub const LEFT_EYE_INNER: Self = Self(42);
    pub const LEFT_EYE_OUTER: Self = Self(43);
    pub const RIGHT_EYE_INNER: Self = Self(44);
    pub const RIGHT_EYE_OUTER: Self = Self(45);
    pub const MOUTH_LEFT: Self = Self(46);
    pub const MOUTH_RIGHT: Self = Self(47);
    /// Top of the nose bridge, between the eyes.
    pub const NOSE_BRIDGE: Self = Self(48);
    pub const NOSE_TIP: Self = Self(49);
    pub const CHIN: Self = Self(50);
    pub const FACE: [Self; 9] = [
        Self::LEFT_EYE_INNER,
        Self::LEFT_EYE_OUTER,
        Self::RIGHT_EYE_INNER,
        Self::RIGHT_EYE_OUTER,
        Self::MOUTH_LEFT,
        Self::MOUTH_RIGHT,
        Self::NOSE_BRIDGE,
        Self::NOSE_TIP,
        Self::CHIN,
    ];

    pub const fn from_index(i: usize) -> Option<Self> {
        if i < DETAIL_COUNT {
            Some(Self(i as u8))
        } else {
            None
        }
    }
    /// Hand point `i` (`0..HAND_POINT_COUNT`) of `side`.
    pub const fn hand(side: HandSide, i: usize) -> Option<Self> {
        if i < HAND_POINT_COUNT {
            Some(Self((side as usize * HAND_POINT_COUNT + i) as u8))
        } else {
            None
        }
    }
    pub const fn index(self) -> usize {
        self.0 as usize
    }
    /// `(side, point index)` when this is a hand point.
    pub const fn hand_point(self) -> Option<(HandSide, usize)> {
        let i = self.0 as usize;
        if i < HAND_POINT_COUNT {
            Some((HandSide::Left, i))
        } else if i < 2 * HAND_POINT_COUNT {
            Some((HandSide::Right, i - HAND_POINT_COUNT))
        } else {
            None
        }
    }
    pub const fn is_face(self) -> bool {
        self.0 as usize >= 2 * HAND_POINT_COUNT && (self.0 as usize) < DETAIL_COUNT
    }
}

impl TryFrom<u8> for DetailPoint {
    type Error = &'static str;
    fn try_from(v: u8) -> Result<Self, Self::Error> {
        Self::from_index(v as usize).ok_or("detail point out of range")
    }
}

impl From<DetailPoint> for u8 {
    fn from(p: DetailPoint) -> u8 {
        p.0
    }
}

/// One 2D detail detection, same pixel conventions as [`crate::Observation2D`].
/// Undetected points are absent, never zero-filled.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct DetailObservation2D {
    pub point: DetailPoint,
    pub u: f32,
    pub v: f32,
    /// Raw model score; not comparable across models.
    pub score: f32,
}

/// Where a fused head orientation came from (highest priority first).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum HeadSource {
    /// VR headset pose.
    Vr,
    /// Face detail points (eyes, nose, mouth, chin).
    Face,
    /// Body joints only (nose, eyes, ears); yaw/pitch coarse, roll weak.
    Body,
}

/// Fused head orientation in the internal world. Head local axes follow the tracker
/// convention in `specs/conventions.md` (+Y up, +Z backward out of the back of the head,
/// +X to the person's right).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct HeadEstimate {
    pub rotation: Quat,
    pub source: HeadSource,
    pub quality: TrackingQuality,
    pub mode: TrackingMode,
    pub time: HostTime,
    pub observation_age_s: f32,
}

/// Fused hand keypoints in the internal world (metres). Missing points are `None`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct HandEstimate {
    pub side: HandSide,
    pub points: [Option<Vec3>; HAND_POINT_COUNT],
    pub quality: TrackingQuality,
    pub mode: TrackingMode,
    pub time: HostTime,
    pub observation_age_s: f32,
}
