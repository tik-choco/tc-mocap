use serde::{Deserialize, Serialize};

/// Semantic joint ids shared by every model and the wire protocol (`u16` on the wire).
///
/// 0..=22 follow the COCO-WholeBody body+foot order. Points that a model defines
/// differently get their own id (e.g. MediaPipe `foot_index` is [`Joint::LeftFootTip`],
/// not a big toe). Same-named joints from different models can still carry different
/// biases; those are corrected per model, never assumed identical.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[repr(u16)]
pub enum Joint {
    Nose = 0,
    LeftEye = 1,
    RightEye = 2,
    LeftEar = 3,
    RightEar = 4,
    LeftShoulder = 5,
    RightShoulder = 6,
    LeftElbow = 7,
    RightElbow = 8,
    LeftWrist = 9,
    RightWrist = 10,
    LeftHip = 11,
    RightHip = 12,
    LeftKnee = 13,
    RightKnee = 14,
    LeftAnkle = 15,
    RightAnkle = 16,
    LeftBigToe = 17,
    LeftSmallToe = 18,
    LeftHeel = 19,
    RightBigToe = 20,
    RightSmallToe = 21,
    RightHeel = 22,
    LeftFootTip = 23,
    RightFootTip = 24,
}

pub const JOINT_COUNT: usize = 25;

impl Joint {
    pub const ALL: [Joint; JOINT_COUNT] = [
        Joint::Nose,
        Joint::LeftEye,
        Joint::RightEye,
        Joint::LeftEar,
        Joint::RightEar,
        Joint::LeftShoulder,
        Joint::RightShoulder,
        Joint::LeftElbow,
        Joint::RightElbow,
        Joint::LeftWrist,
        Joint::RightWrist,
        Joint::LeftHip,
        Joint::RightHip,
        Joint::LeftKnee,
        Joint::RightKnee,
        Joint::LeftAnkle,
        Joint::RightAnkle,
        Joint::LeftBigToe,
        Joint::LeftSmallToe,
        Joint::LeftHeel,
        Joint::RightBigToe,
        Joint::RightSmallToe,
        Joint::RightHeel,
        Joint::LeftFootTip,
        Joint::RightFootTip,
    ];

    pub fn from_u16(v: u16) -> Option<Joint> {
        Joint::ALL.get(v as usize).copied()
    }

    pub const fn index(self) -> usize {
        self as usize
    }

    /// Left/right counterpart (identity for midline joints).
    pub fn mirrored(self) -> Joint {
        use Joint::*;
        match self {
            Nose => Nose,
            LeftEye => RightEye,
            RightEye => LeftEye,
            LeftEar => RightEar,
            RightEar => LeftEar,
            LeftShoulder => RightShoulder,
            RightShoulder => LeftShoulder,
            LeftElbow => RightElbow,
            RightElbow => LeftElbow,
            LeftWrist => RightWrist,
            RightWrist => LeftWrist,
            LeftHip => RightHip,
            RightHip => LeftHip,
            LeftKnee => RightKnee,
            RightKnee => LeftKnee,
            LeftAnkle => RightAnkle,
            RightAnkle => LeftAnkle,
            LeftBigToe => RightBigToe,
            RightBigToe => LeftBigToe,
            LeftSmallToe => RightSmallToe,
            RightSmallToe => LeftSmallToe,
            LeftHeel => RightHeel,
            RightHeel => LeftHeel,
            LeftFootTip => RightFootTip,
            RightFootTip => LeftFootTip,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ids_roundtrip_and_mirror_is_involution() {
        for (i, j) in Joint::ALL.iter().enumerate() {
            assert_eq!(j.index(), i);
            assert_eq!(Joint::from_u16(i as u16), Some(*j));
            assert_eq!(j.mirrored().mirrored(), *j);
        }
        assert_eq!(Joint::from_u16(JOINT_COUNT as u16), None);
    }
}
