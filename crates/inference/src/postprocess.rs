//! Validated tensor decoding in source-frame pixels.

use crate::{
    InferenceError, Roi,
    manifest::{DetailMapping, JointMapping},
    preprocess::{Affine2D, error, validate_roi},
};
use mocap_core::{DetailObservation2D, DetailPoint, Joint, Observation2D};
use std::collections::HashSet;

fn validate_mapping(mapping: &[JointMapping], count: usize) -> Result<(), InferenceError> {
    let mut indices = HashSet::new();
    let mut joints = HashSet::new();
    for m in mapping {
        if m.model_index >= count
            || Joint::from_u16(m.joint_id).is_none()
            || !indices.insert(m.model_index)
            || !joints.insert(m.joint_id)
        {
            return Err(error("invalid output joint mapping"));
        }
    }
    Ok(())
}

fn peak(values: &[f32]) -> Option<(usize, f32)> {
    if values.is_empty() || values.iter().any(|v| !v.is_finite()) {
        return None;
    }
    let mut best = (0, values[0]);
    for (i, &value) in values.iter().enumerate().skip(1) {
        if value > best.1 {
            best = (i, value);
        }
    }
    Some(best)
}

/// Borrowed batch-one SimCC tensors, flattened as `[keypoint, bin]`.
#[derive(Clone, Copy)]
pub struct SimccOutput<'a> {
    pub x: &'a [f32],
    pub y: &'a [f32],
    pub keypoints: usize,
    pub x_bins: usize,
    pub y_bins: usize,
    pub split_ratio: f32,
}

/// Decode argmax / split ratio; score is the smaller axis maximum.
pub fn decode_simcc(
    output: SimccOutput<'_>,
    mapping: &[JointMapping],
    affine: Affine2D,
    threshold: f32,
) -> Result<Vec<Observation2D>, InferenceError> {
    let SimccOutput {
        x,
        y,
        keypoints,
        x_bins,
        y_bins,
        split_ratio,
    } = output;
    validate_mapping(mapping, keypoints)?;
    if keypoints == 0
        || x_bins == 0
        || y_bins == 0
        || keypoints.checked_mul(x_bins) != Some(x.len())
        || keypoints.checked_mul(y_bins) != Some(y.len())
        || !split_ratio.is_finite()
        || split_ratio <= 0.0
        || !threshold.is_finite()
        || !affine.is_finite()
    {
        return Err(error("invalid SimCC tensor or decode configuration"));
    }
    let mut joints = Vec::with_capacity(mapping.len());
    for m in mapping {
        let k = m.model_index;
        let Some((u, sx)) = peak(&x[k * x_bins..(k + 1) * x_bins]) else {
            continue;
        };
        let Some((v, sy)) = peak(&y[k * y_bins..(k + 1) * y_bins]) else {
            continue;
        };
        let score = sx.min(sy);
        if score < threshold {
            continue;
        }
        let (u, v) = affine.transform(u as f32 / split_ratio, v as f32 / split_ratio);
        if !u.is_finite() || !v.is_finite() {
            continue;
        }
        if let Some(joint) = Joint::from_u16(m.joint_id) {
            joints.push(Observation2D {
                joint,
                u,
                v,
                score,
                visibility: None,
            });
        }
    }
    Ok(joints)
}

/// Argmax heatmap decoding; scale affine coefficients to heatmap pixels first.
pub fn decode_heatmap(
    values: &[f32],
    shape: [usize; 3],
    mapping: &[JointMapping],
    heatmap_to_frame: Affine2D,
    threshold: f32,
) -> Result<Vec<Observation2D>, InferenceError> {
    let [count, h, w] = shape;
    validate_mapping(mapping, count)?;
    let plane = h
        .checked_mul(w)
        .ok_or_else(|| error("heatmap shape overflow"))?;
    if count == 0
        || plane == 0
        || count.checked_mul(plane) != Some(values.len())
        || !heatmap_to_frame.is_finite()
        || !threshold.is_finite()
    {
        return Err(error("invalid heatmap"));
    }
    let mut joints = Vec::with_capacity(mapping.len());
    for m in mapping {
        if let Some((index, score)) =
            peak(&values[m.model_index * plane..(m.model_index + 1) * plane])
            && score >= threshold
        {
            let (u, v) = heatmap_to_frame.transform((index % w) as f32, (index / w) as f32);
            if u.is_finite()
                && v.is_finite()
                && let Some(joint) = Joint::from_u16(m.joint_id)
            {
                joints.push(Observation2D {
                    joint,
                    u,
                    v,
                    score,
                    visibility: None,
                });
            }
        }
    }
    Ok(joints)
}

/// Decode argmax / split ratio; score is the smaller axis maximum.
pub fn decode_simcc_details(
    output: SimccOutput<'_>,
    mapping: &[DetailMapping],
    affine: Affine2D,
    threshold: f32,
) -> Result<Vec<DetailObservation2D>, InferenceError> {
    let SimccOutput {
        x,
        y,
        keypoints,
        x_bins,
        y_bins,
        split_ratio,
    } = output;
    validate_detail_mapping(mapping, keypoints)?;
    if keypoints == 0
        || x_bins == 0
        || y_bins == 0
        || keypoints.checked_mul(x_bins) != Some(x.len())
        || keypoints.checked_mul(y_bins) != Some(y.len())
        || !split_ratio.is_finite()
        || split_ratio <= 0.0
        || !threshold.is_finite()
        || !affine.is_finite()
    {
        return Err(error("invalid SimCC tensor or decode configuration"));
    }
    let mut joints = Vec::with_capacity(mapping.len());
    for m in mapping {
        let k = m.model_index;
        let Some((u, sx)) = peak(&x[k * x_bins..(k + 1) * x_bins]) else {
            continue;
        };
        let Some((v, sy)) = peak(&y[k * y_bins..(k + 1) * y_bins]) else {
            continue;
        };
        let score = sx.min(sy);
        if score < threshold {
            continue;
        }
        let (u, v) = affine.transform(u as f32 / split_ratio, v as f32 / split_ratio);
        if !u.is_finite() || !v.is_finite() {
            continue;
        }
        if let Ok(joint) = DetailPoint::try_from(m.detail_id) {
            joints.push(DetailObservation2D {
                point: joint,
                u,
                v,
                score,
            });
        }
    }
    Ok(joints)
}

/// Argmax heatmap decoding; scale affine coefficients to heatmap pixels first.
pub fn decode_heatmap_details(
    values: &[f32],
    shape: [usize; 3],
    mapping: &[DetailMapping],
    heatmap_to_frame: Affine2D,
    threshold: f32,
) -> Result<Vec<DetailObservation2D>, InferenceError> {
    let [count, h, w] = shape;
    validate_detail_mapping(mapping, count)?;
    let plane = h
        .checked_mul(w)
        .ok_or_else(|| error("heatmap shape overflow"))?;
    if count == 0
        || plane == 0
        || count.checked_mul(plane) != Some(values.len())
        || !heatmap_to_frame.is_finite()
        || !threshold.is_finite()
    {
        return Err(error("invalid heatmap"));
    }
    let mut joints = Vec::with_capacity(mapping.len());
    for m in mapping {
        if let Some((index, score)) =
            peak(&values[m.model_index * plane..(m.model_index + 1) * plane])
            && score >= threshold
        {
            let (u, v) = heatmap_to_frame.transform((index % w) as f32, (index / w) as f32);
            if u.is_finite()
                && v.is_finite()
                && let Ok(joint) = DetailPoint::try_from(m.detail_id)
            {
                joints.push(DetailObservation2D {
                    point: joint,
                    u,
                    v,
                    score,
                });
            }
        }
    }
    Ok(joints)
}

/// Person rectangle and raw detector score.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Detection {
    pub roi: Roi,
    pub score: f32,
}

/// Intersection over union for finite positive rectangles.
pub fn iou(a: Roi, b: Roi) -> f32 {
    if validate_roi(a).is_err() || validate_roi(b).is_err() {
        return 0.0;
    }
    let [ax, ay, aw, ah] = [a.x, a.y, a.width, a.height].map(f64::from);
    let [bx, by, bw, bh] = [b.x, b.y, b.width, b.height].map(f64::from);
    let area = ((ax + aw).min(bx + bw) - ax.max(bx)).max(0.0)
        * ((ay + ah).min(by + bh) - ay.max(by)).max(0.0);
    (area / (aw * ah + bw * bh - area).max(f64::MIN_POSITIVE)) as f32
}

/// Decode `[1,N,5]` xyxy+score and `[1,N]` integer labels, then optional NMS.
pub fn decode_detector(
    dets: &[f32],
    labels: &[i64],
    person_class: i64,
    threshold: f32,
    nms_threshold: Option<f32>,
    affine: Affine2D,
) -> Result<Vec<Detection>, InferenceError> {
    if labels.len().checked_mul(5) != Some(dets.len())
        || !threshold.is_finite()
        || !affine.is_finite()
        || nms_threshold.is_some_and(|v| !v.is_finite() || !(0.0..=1.0).contains(&v))
    {
        return Err(error("invalid detector tensors or configuration"));
    }
    let mut result = Vec::new();
    for (row, &label) in dets.chunks_exact(5).zip(labels) {
        if label != person_class
            || row.iter().any(|v| !v.is_finite())
            || row[4] < threshold
            || row[2] <= row[0]
            || row[3] <= row[1]
        {
            continue;
        }
        let corners = [
            (row[0], row[1]),
            (row[2], row[1]),
            (row[0], row[3]),
            (row[2], row[3]),
        ]
        .map(|(x, y)| affine.transform(x, y));
        let x = corners.iter().map(|p| p.0).fold(f32::INFINITY, f32::min);
        let y = corners.iter().map(|p| p.1).fold(f32::INFINITY, f32::min);
        let roi = Roi {
            x,
            y,
            width: corners
                .iter()
                .map(|p| p.0)
                .fold(f32::NEG_INFINITY, f32::max)
                - x,
            height: corners
                .iter()
                .map(|p| p.1)
                .fold(f32::NEG_INFINITY, f32::max)
                - y,
        };
        if validate_roi(roi).is_ok() {
            result.push(Detection { roi, score: row[4] });
        }
    }
    result.sort_by(|a, b| b.score.total_cmp(&a.score));
    let mut kept: Vec<Detection> = Vec::new();
    for detection in result {
        if !nms_threshold.is_some_and(|t| {
            kept.iter()
                .any(|previous| iou(previous.roi, detection.roi) > t)
        }) {
            kept.push(detection);
        }
    }
    Ok(kept)
}

fn validate_detail_mapping(mapping: &[DetailMapping], count: usize) -> Result<(), InferenceError> {
    let mut indices = HashSet::new();
    let mut points = HashSet::new();
    for m in mapping {
        if m.model_index >= count
            || DetailPoint::try_from(m.detail_id).is_err()
            || !indices.insert(m.model_index)
            || !points.insert(m.detail_id)
        {
            return Err(error("invalid output detail mapping"));
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::preprocess::roi_affine;
    #[test]
    fn detail_and_body_decoders_share_source_pixel_geometry() {
        let affine = roi_affine(
            Roi {
                x: 13.25,
                y: 17.5,
                width: 80.0,
                height: 80.0,
            },
            256,
            256,
            1.25,
        )
        .unwrap();
        let mut x = vec![0.0; 512];
        let mut y = vec![0.0; 512];
        x[101] = 0.8;
        y[203] = 0.7;
        let tensor = SimccOutput {
            x: &x,
            y: &y,
            keypoints: 1,
            x_bins: 512,
            y_bins: 512,
            split_ratio: 2.0,
        };
        let body = decode_simcc(
            tensor,
            &[JointMapping {
                model_index: 0,
                joint_id: 9,
            }],
            affine,
            0.3,
        )
        .unwrap();
        let details = decode_simcc_details(
            tensor,
            &[DetailMapping {
                model_index: 0,
                detail_id: 50,
            }],
            affine,
            0.3,
        )
        .unwrap();
        assert_eq!(details[0].point, DetailPoint::CHIN);
        assert_eq!(
            (body[0].u, body[0].v, body[0].score),
            (details[0].u, details[0].v, details[0].score)
        );
        assert!(
            decode_simcc_details(
                tensor,
                &[DetailMapping {
                    model_index: 0,
                    detail_id: 51
                }],
                affine,
                0.3
            )
            .is_err()
        );
        let heat = decode_heatmap_details(
            &[0.0, 0.0, 0.0, 0.9],
            [1, 2, 2],
            &[DetailMapping {
                model_index: 0,
                detail_id: 0,
            }],
            affine,
            0.3,
        )
        .unwrap();
        assert_eq!((heat[0].u, heat[0].v), affine.transform(1.0, 1.0));
    }
    #[test]
    fn synthetic_simcc_maps_to_frame_and_omits_low_scores() {
        let affine = roi_affine(
            Roi {
                x: 10.0,
                y: 20.0,
                width: 100.0,
                height: 200.0,
            },
            100,
            200,
            1.0,
        )
        .expect("affine");
        let mut x = vec![0.0; 400];
        let mut y = vec![0.0; 800];
        x[60] = 0.9;
        y[160] = 0.8;
        x[250] = 0.1;
        y[450] = 0.1;
        let mapping = [
            JointMapping {
                model_index: 0,
                joint_id: 0,
            },
            JointMapping {
                model_index: 1,
                joint_id: 5,
            },
        ];
        let joints = decode_simcc(
            SimccOutput {
                x: &x,
                y: &y,
                keypoints: 2,
                x_bins: 200,
                y_bins: 400,
                split_ratio: 2.0,
            },
            &mapping,
            affine,
            0.5,
        )
        .expect("decode");
        assert_eq!(joints.len(), 1);
        assert_eq!((joints[0].u, joints[0].v), (40.0, 100.0));
        assert_eq!(joints[0].score, 0.8);
        x[60] = f32::NAN;
        assert!(
            decode_simcc(
                SimccOutput {
                    x: &x,
                    y: &y,
                    keypoints: 2,
                    x_bins: 200,
                    y_bins: 400,
                    split_ratio: 2.0
                },
                &mapping,
                affine,
                0.5
            )
            .expect("decode")
            .is_empty()
        );
    }
    #[test]
    fn detector_filters_labels_and_nms() {
        let a = Affine2D {
            a: 2.0,
            b: 0.0,
            tx: 10.0,
            c: 0.0,
            d: 2.0,
            ty: 20.0,
        };
        let dets = [
            0.0, 0.0, 10.0, 10.0, 0.9, 1.0, 1.0, 10.0, 10.0, 0.8, 20.0, 20.0, 30.0, 30.0, 0.99,
        ];
        let result = decode_detector(&dets, &[0, 0, 1], 0, 0.5, Some(0.5), a).expect("decode");
        assert_eq!(result.len(), 1);
        assert_eq!(
            result[0].roi,
            Roi {
                x: 10.0,
                y: 20.0,
                width: 20.0,
                height: 20.0
            }
        );
        assert_eq!(
            decode_detector(&dets, &[0, 0, 1], 0, 0.5, None, a)
                .expect("decode")
                .len(),
            2
        );
        assert!(decode_detector(&dets, &[0], 0, 0.5, None, a).is_err());
    }
    #[test]
    fn heatmap_peak() {
        let a = Affine2D {
            a: 4.0,
            b: 0.0,
            tx: 10.0,
            c: 0.0,
            d: 4.0,
            ty: 20.0,
        };
        let result = decode_heatmap(
            &[0.0, 0.0, 0.0, 0.8],
            [1, 2, 2],
            &[JointMapping {
                model_index: 0,
                joint_id: 15,
            }],
            a,
            0.5,
        )
        .expect("decode");
        assert_eq!((result[0].u, result[0].v), (14.0, 24.0));
    }
}
