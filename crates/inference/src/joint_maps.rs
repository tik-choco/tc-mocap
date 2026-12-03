//! Shared PC mappings. MediaPipe mapping is owned by the PWA.

use crate::manifest::JointMapping;
use mocap_core::Joint;

/// COCO-WholeBody body and feet for RTMW/RTMPose; body and feet only.
pub fn wholebody_body_feet() -> Vec<JointMapping> {
    Joint::ALL[..23]
        .iter()
        .enumerate()
        .map(|(model_index, joint)| JointMapping {
            model_index,
            joint_id: *joint as u16,
        })
        .collect()
}

/// COCO-WholeBody anatomical hands and selected iBUG face landmarks.
pub fn wholebody_details() -> Vec<crate::manifest::DetailMapping> {
    (0..42)
        .map(|i| crate::manifest::DetailMapping {
            model_index: 91 + i,
            detail_id: i as u8,
        })
        .chain(
            [42, 45, 39, 36, 54, 48, 27, 30, 8]
                .into_iter()
                .enumerate()
                .map(|(i, face)| crate::manifest::DetailMapping {
                    model_index: 23 + face,
                    detail_id: 42 + i as u8,
                }),
        )
        .collect()
}
