//! Establish a body floor frame from training observations only.
//!
//! These gates check consistency, not anatomical or metric accuracy. In
//! particular, heel/toe detections need not coincide with the physical sole and
//! the ear-height ratio below is an approximate engineering assumption. Clothing,
//! shoes, posture and user-entered height can bias the resulting scale/floor.

use super::{BodyAnchoredGate, BodyWorldConfidence, Estimate};
use crate::geometry::percentile;
use mocap_core::{Joint, Mat3, Point3, Quat, Vec3};

const EAR_HEIGHT_RATIO: f64 = 0.936;
const MIN_STANDING_FRAMES: usize = 12;

struct Standing {
    up: Vec3,
    right: Vec3,
    hip: Point3,
    ear: Option<Point3>,
    contacts: Vec<Point3>,
    toes_forward: Vec<Vec3>,
}

/// Candidate frame counts [upright/leg evidence, ear evidence, foot evidence],
/// before robust up/floor consistency gates. Counts never imply acceptance.
pub(super) fn evidence_counts(estimate: &Estimate) -> [usize; 3] {
    estimate
        .points
        .iter()
        .filter_map(standing_frame)
        .fold([0; 3], |mut counts, frame| {
            counts[0] += 1;
            counts[1] += usize::from(frame.ear.is_some());
            counts[2] += usize::from(!frame.contacts.is_empty());
            counts
        })
}

/// Apply a positive similarity to the reconstruction, preserving projection.
///
/// Returns `FloorUnobservable` for missing standing/contact evidence, an
/// unstable floor, up, scale or facing; `MirroredImageSuspected` when observed
/// toe directions consistently oppose the anatomical shoulder/hip normal; and
/// `DegenerateGeometry` for nonfinite input or an invalid transform. Absence of
/// mirror suspicion does not establish that the source images are unmirrored.
/// No mutation takes place until every world-frame gate passes.
pub(super) fn normalize(
    estimate: &mut Estimate,
    height_m: f64,
) -> Result<BodyWorldConfidence, BodyAnchoredGate> {
    if !height_m.is_finite()
        || height_m <= 0.0
        || estimate
            .points
            .iter()
            .flatten()
            .flatten()
            .any(|p| !finite(p))
        || estimate.models.iter().any(|m| {
            !m.extrinsics.rotation.coords.iter().all(|v| v.is_finite())
                || !m.extrinsics.translation.iter().all(|v| v.is_finite())
        })
    {
        return Err(BodyAnchoredGate::DegenerateGeometry);
    }
    let standing: Vec<_> = estimate.points.iter().filter_map(standing_frame).collect();
    if standing.len() < MIN_STANDING_FRAMES {
        return Err(BodyAnchoredGate::FloorUnobservable);
    }
    let torso_up = median_vec(&standing.iter().map(|s| s.up).collect::<Vec<_>>())
        .try_normalize(1e-10)
        .ok_or(BodyAnchoredGate::FloorUnobservable)?;
    let standing: Vec<_> = standing
        .into_iter()
        .filter(|s| s.up.dot(&torso_up) >= 15_f64.to_radians().cos())
        .collect();
    if standing.len() < MIN_STANDING_FRAMES {
        return Err(BodyAnchoredGate::FloorUnobservable);
    }
    // Ear, leg and contact evidence need not all survive in the same frame.
    // Each evidence family still needs twelve distinct upright frames; missing
    // points are never filled from a model, the opposite limb or another time.
    let ear_heights: Vec<_> = standing
        .iter()
        .filter_map(|s| s.ear.map(|ear| ear.coords.dot(&torso_up)))
        .collect();
    let contact_frames: Vec<_> = standing.iter().filter(|s| !s.contacts.is_empty()).collect();
    if ear_heights.len() < MIN_STANDING_FRAMES || contact_frames.len() < MIN_STANDING_FRAMES {
        return Err(BodyAnchoredGate::FloorUnobservable);
    }
    let contact_heights: Vec<_> = contact_frames
        .iter()
        .map(|s| {
            s.contacts
                .iter()
                .map(|p| p.coords.dot(&torso_up))
                .sum::<f64>()
                / s.contacts.len() as f64
        })
        .collect();
    let ear_to_feet = percentile(&ear_heights, 0.5) - percentile(&contact_heights, 0.3);
    if !ear_to_feet.is_finite() || ear_to_feet <= 1e-8 {
        return Err(BodyAnchoredGate::FloorUnobservable);
    }

    // Select low contact *frames*, retaining both heels and toes. Selecting only
    // individual low landmarks can leave a collinear pair of static heels and
    // incorrectly make floor tilt appear observable.
    let low = percentile(&contact_heights, 0.3);
    let contacts: Vec<_> = contact_frames
        .iter()
        .zip(&contact_heights)
        .filter(|(_, h)| **h <= low + ear_to_feet * 0.015)
        .flat_map(|(s, _)| s.contacts.iter().copied())
        .collect();
    let (floor_center, up, residuals) = floor_plane(&contacts, torso_up, ear_to_feet)?;
    let up_spread_deg = percentile(
        &standing
            .iter()
            .map(|s| s.up.dot(&up).clamp(-1.0, 1.0).acos().to_degrees())
            .collect::<Vec<_>>(),
        0.9,
    );
    if up_spread_deg > 15.0 {
        return Err(BodyAnchoredGate::FloorUnobservable);
    }

    let statures: Vec<_> = standing
        .iter()
        .filter_map(|s| {
            s.ear
                .map(|ear| (ear.coords - floor_center).dot(&up) / EAR_HEIGHT_RATIO)
        })
        .collect();
    let stature = percentile(&statures, 0.5);
    let scale_relative_mad = mad(&statures, stature) / stature;
    let scale = height_m / stature;
    if !scale.is_finite()
        || scale <= 0.0
        || !scale_relative_mad.is_finite()
        || scale_relative_mad > 0.04
    {
        return Err(BodyAnchoredGate::FloorUnobservable);
    }

    let rights: Vec<_> = standing
        .iter()
        .filter_map(|s| (s.right - up * s.right.dot(&up)).try_normalize(1e-10))
        .collect();
    let right_sum = rights.iter().copied().sum::<Vec3>();
    let facing_concentration = right_sum.norm() / rights.len() as f64;
    if !facing_concentration.is_finite() || facing_concentration < 0.65 {
        return Err(BodyAnchoredGate::FloorUnobservable);
    }
    let right = (median_vec(&rights) - up * median_vec(&rights).dot(&up))
        .try_normalize(1e-10)
        .ok_or(BodyAnchoredGate::FloorUnobservable)?;
    let backward = right.cross(&up);
    // Use each frame's anatomical facing, so turning during collection does
    // not turn an otherwise valid toe direction into a mirror warning.
    let toe_frame_alignment: Vec<Vec<f64>> = standing
        .iter()
        .map(|s| {
            let forward = -s.right.cross(&up);
            s.toes_forward
                .iter()
                .filter_map(move |d| {
                    (d - up * d.dot(&up))
                        .try_normalize(1e-10)
                        .map(|d| d.dot(&forward))
                })
                .collect()
        })
        .collect();
    if toe_frame_alignment.iter().filter(|a| !a.is_empty()).count() < MIN_STANDING_FRAMES {
        return Err(BodyAnchoredGate::FloorUnobservable);
    }
    let toe_alignment: Vec<_> = toe_frame_alignment.into_iter().flatten().collect();
    if percentile(&toe_alignment, 0.5) < -0.35 {
        return Err(BodyAnchoredGate::MirroredImageSuspected);
    }
    if percentile(&toe_alignment, 0.2) < 0.15 {
        return Err(BodyAnchoredGate::FloorUnobservable);
    }

    // Take the horizontal median in the inferred body axes, rather than the
    // arbitrary reconstruction axes, so gauge rotation cannot change origin.
    let median_hip_axis = |axis: Vec3| {
        percentile(
            &standing
                .iter()
                .map(|s| (s.hip.coords - floor_center).dot(&axis))
                .collect::<Vec<_>>(),
            0.5,
        )
    };
    let origin =
        floor_center + right * median_hip_axis(right) + backward * median_hip_axis(backward);
    let world_rotation = Quat::from_matrix(&Mat3::from_rows(&[
        right.transpose(),
        up.transpose(),
        backward.transpose(),
    ]));
    // new_world = scale * Q * (old_world - origin). Camera coordinates scale
    // by the same positive factor, which preserves normalized/image pixels:
    // R_new = R_old Q^-1, t_new = scale (t_old + R_old origin).
    let models: Vec<_> = estimate
        .models
        .iter()
        .map(|model| {
            let mut model = *model;
            let old_rotation = model.extrinsics.rotation;
            model.extrinsics.rotation = old_rotation * world_rotation.inverse();
            model.extrinsics.translation =
                (model.extrinsics.translation + old_rotation * origin) * scale;
            model
        })
        .collect();
    let points: Vec<_> = estimate
        .points
        .iter()
        .map(|frame| {
            frame.map(|p| p.map(|p| Point3::from(world_rotation * (p.coords - origin) * scale)))
        })
        .collect();
    if models
        .iter()
        .any(|m| !m.extrinsics.translation.iter().all(|v| v.is_finite()))
        || points.iter().flatten().flatten().any(|p| !finite(p))
    {
        return Err(BodyAnchoredGate::DegenerateGeometry);
    }
    estimate.models = models;
    estimate.points = points;
    Ok(BodyWorldConfidence {
        standing_frames: standing.len(),
        ear_frames: ear_heights.len(),
        contact_frames: contact_frames.len(),
        scale_relative_mad,
        floor_mad_m: mad(&residuals, percentile(&residuals, 0.5)) * scale,
        up_spread_deg,
        facing_concentration,
        anthropometric_ratio: EAR_HEIGHT_RATIO,
    })
}

fn standing_frame(frame: &[Option<Point3>; 25]) -> Option<Standing> {
    use Joint::*;
    let get = |j: Joint| frame[j.index()];
    let shoulder = midpoint(get(LeftShoulder)?, get(RightShoulder)?);
    let hip = midpoint(get(LeftHip)?, get(RightHip)?);
    let ear = get(LeftEar)
        .zip(get(RightEar))
        .map(|(left, right)| midpoint(left, right));
    let torso = shoulder - hip;
    let up = torso.try_normalize(1e-10)?;
    let shoulder_right = (get(RightShoulder)? - get(LeftShoulder)?).try_normalize(1e-10)?;
    let hip_right = (get(RightHip)? - get(LeftHip)?).try_normalize(1e-10)?;
    if shoulder_right.dot(&hip_right) < 0.7
        || ear.is_some_and(|ear| (ear - shoulder).dot(&up) < torso.norm() * 0.15)
    {
        return None;
    }
    let mut complete_legs = 0;
    for (h, k, a) in [
        (LeftHip, LeftKnee, LeftAnkle),
        (RightHip, RightKnee, RightAnkle),
    ] {
        let (Some(hip), Some(knee), Some(ankle)) = (get(h), get(k), get(a)) else {
            continue;
        };
        let thigh = (hip - knee).try_normalize(1e-10)?;
        let shin = (knee - ankle).try_normalize(1e-10)?;
        if thigh.dot(&shin) < 0.94 || thigh.dot(&up) < 0.85 || shin.dot(&up) < 0.85 {
            return None;
        }
        complete_legs += 1;
    }
    if complete_legs == 0 {
        return None;
    }
    let toe = |big, small, tip| match (get(big), get(small), get(tip)) {
        (Some(big), Some(small), _) => Some(midpoint(big, small)),
        (Some(big), None, _) => Some(big),
        (None, Some(small), _) => Some(small),
        (None, None, tip) => tip,
    };
    let mut contacts = Vec::new();
    let mut toes_forward = Vec::new();
    for (heel, big, small, tip) in [
        (LeftHeel, LeftBigToe, LeftSmallToe, LeftFootTip),
        (RightHeel, RightBigToe, RightSmallToe, RightFootTip),
    ] {
        let (Some(heel), Some(toe)) = (get(heel), toe(big, small, tip)) else {
            continue;
        };
        let direction = toe - heel;
        if direction
            .try_normalize(1e-10)
            .is_none_or(|d| d.dot(&up).abs() > 0.2)
        {
            continue;
        }
        contacts.extend([heel, toe]);
        toes_forward.push(direction);
    }
    Some(Standing {
        up,
        right: (shoulder_right + hip_right).try_normalize(1e-10)?,
        hip,
        ear,
        contacts,
        toes_forward,
    })
}

fn floor_plane(
    contacts: &[Point3],
    torso_up: Vec3,
    ear_height: f64,
) -> Result<(Vec3, Vec3, Vec<f64>), BodyAnchoredGate> {
    if contacts.len() < 12 {
        return Err(BodyAnchoredGate::FloorUnobservable);
    }
    let mut kept = contacts.to_vec();
    let mut result = None;
    for _ in 0..3 {
        let center = kept.iter().map(|p| p.coords).sum::<Vec3>() / kept.len() as f64;
        let scatter = kept.iter().fold(Mat3::zeros(), |m, p| {
            let d = p.coords - center;
            m + d * d.transpose()
        }) / kept.len() as f64;
        let eigen = scatter.symmetric_eigen();
        let mut order = [0, 1, 2];
        order.sort_by(|&a, &b| eigen.eigenvalues[a].total_cmp(&eigen.eigenvalues[b]));
        let values = eigen.eigenvalues;
        if !values.iter().all(|v| v.is_finite())
            || values[order[1]] < ear_height.powi(2) * 1e-5
            || values[order[1]] < values[order[2]] * 0.003
        {
            return Err(BodyAnchoredGate::FloorUnobservable);
        }
        let mut normal = eigen.eigenvectors.column(order[0]).into_owned();
        if normal.dot(&torso_up) < 0.0 {
            normal = -normal;
        }
        if normal.dot(&torso_up) < 12_f64.to_radians().cos() {
            return Err(BodyAnchoredGate::FloorUnobservable);
        }
        let signed: Vec<_> = contacts
            .iter()
            .map(|p| (p.coords - center).dot(&normal))
            .collect();
        let offset = percentile(&signed, 0.5);
        let center = center + normal * offset;
        let residuals: Vec<_> = signed.iter().map(|d| d - offset).collect();
        let floor_mad = mad(&residuals, 0.0);
        if floor_mad > ear_height * 0.015
            || percentile(&residuals.iter().map(|v| v.abs()).collect::<Vec<_>>(), 0.9)
                > ear_height * 0.04
        {
            return Err(BodyAnchoredGate::FloorUnobservable);
        }
        let cutoff = (floor_mad * 3.0).max(ear_height * 0.003);
        kept = contacts
            .iter()
            .zip(&residuals)
            .filter(|(_, r)| r.abs() <= cutoff)
            .map(|(p, _)| *p)
            .collect();
        if kept.len() < 12 || kept.len() * 2 < contacts.len() {
            return Err(BodyAnchoredGate::FloorUnobservable);
        }
        // Fit/trim around the median plane, but place y=0 at the low tenth
        // percentile of retained contact landmarks. This limits upward bias
        // from lifted feet without letting a single low outlier define floor.
        // It is still a landmark-based floor, not a measured physical sole.
        let floor_offset = percentile(
            &kept
                .iter()
                .map(|p| (p.coords - center).dot(&normal))
                .collect::<Vec<_>>(),
            0.1,
        );
        result = Some((center + normal * floor_offset, normal, residuals));
    }
    result.ok_or(BodyAnchoredGate::FloorUnobservable)
}

fn midpoint(a: Point3, b: Point3) -> Point3 {
    Point3::from((a.coords + b.coords) * 0.5)
}

fn median_vec(values: &[Vec3]) -> Vec3 {
    Vec3::from_fn(|axis, _| percentile(&values.iter().map(|v| v[axis]).collect::<Vec<_>>(), 0.5))
}

fn mad(values: &[f64], center: f64) -> f64 {
    percentile(
        &values
            .iter()
            .map(|v| (v - center).abs())
            .collect::<Vec<_>>(),
        0.5,
    )
}

fn finite(p: &Point3) -> bool {
    p.coords.iter().all(|v| v.is_finite())
}

#[cfg(test)]
mod tests {
    use super::*;
    use mocap_core::{CameraModel, Distortion, Extrinsics, ImageSize, Intrinsics};

    fn fixture() -> Estimate {
        let mut points = Vec::new();
        for i in 0..24 {
            let mut frame = [None; 25];
            let drift = Vec3::new((i as f64 * 0.31).sin() * 0.07, 0.0, i as f64 * 0.008);
            for (joint, x, y, z) in [
                (Joint::LeftEar, -0.07, 1.7 * EAR_HEIGHT_RATIO, 0.0),
                (Joint::RightEar, 0.07, 1.7 * EAR_HEIGHT_RATIO, 0.0),
                (Joint::LeftShoulder, -0.2, 1.35, 0.0),
                (Joint::RightShoulder, 0.2, 1.35, 0.0),
                (Joint::LeftHip, -0.12, 0.9, 0.0),
                (Joint::RightHip, 0.12, 0.9, 0.0),
                (Joint::LeftKnee, -0.12, 0.48, 0.0),
                (Joint::RightKnee, 0.12, 0.48, 0.0),
                (Joint::LeftAnkle, -0.12, 0.08, 0.0),
                (Joint::RightAnkle, 0.12, 0.08, 0.0),
                (Joint::LeftHeel, -0.12, 0.0, 0.06),
                (Joint::RightHeel, 0.12, 0.0, 0.06),
                (Joint::LeftFootTip, -0.12, 0.0, -0.15),
                (Joint::RightFootTip, 0.12, 0.0, -0.15),
            ] {
                frame[joint.index()] = Some(Point3::from(Vec3::new(x, y, z) + drift));
            }
            points.push(frame);
        }
        Estimate {
            models: vec![CameraModel {
                intrinsics: Intrinsics {
                    size: ImageSize {
                        width: 1280,
                        height: 720,
                    },
                    fx: 900.0,
                    fy: 910.0,
                    cx: 640.0,
                    cy: 360.0,
                    distortion: Distortion::default(),
                    revision: 1,
                },
                extrinsics: Extrinsics {
                    rotation: Quat::identity(),
                    translation: Vec3::new(0.0, -0.8, 5.0),
                },
            }],
            lags: vec![0.017],
            points,
        }
    }

    #[test]
    fn similarity_normalization_preserves_pixels_and_restores_floor_and_height() {
        let mut estimate = fixture();
        let rotation = Quat::from_euler_angles(0.3, -0.7, 0.4);
        let offset = Vec3::new(3.0, -2.0, 5.0);
        let arbitrary_scale = 2.7;
        for frame in &mut estimate.points {
            for p in frame.iter_mut().flatten() {
                *p = Point3::from(rotation * p.coords * arbitrary_scale + offset);
            }
        }
        for camera in &mut estimate.models {
            camera.extrinsics.rotation *= rotation.inverse();
            camera.extrinsics.translation = camera.extrinsics.translation * arbitrary_scale
                - camera.extrinsics.rotation * offset;
        }
        let before = estimate.clone();
        let confidence = normalize(&mut estimate, 1.7).unwrap();
        assert_eq!(confidence.standing_frames, 24);
        assert!(confidence.floor_mad_m < 1e-10);
        assert!(confidence.scale_relative_mad < 1e-10);
        assert!(confidence.up_spread_deg < 1e-5);
        assert!(confidence.facing_concentration > 0.999);
        assert_eq!(estimate.lags, before.lags);
        for (frame, old) in estimate.points.iter().zip(&before.points) {
            for (point, previous) in frame
                .iter()
                .zip(old)
                .filter_map(|(p, o)| Some((p.as_ref()?, o.as_ref()?)))
            {
                let a = estimate.models[0].project(point).unwrap();
                let b = before.models[0].project(previous).unwrap();
                assert!((a - b).norm() < 1e-8);
            }
            assert!(frame[Joint::LeftHeel.index()].unwrap().y.abs() < 1e-10);
            assert!(
                (frame[Joint::LeftEar.index()].unwrap().y - 1.7 * EAR_HEIGHT_RATIO).abs() < 1e-10
            );
            let shoulder_right = frame[Joint::RightShoulder.index()].unwrap()
                - frame[Joint::LeftShoulder.index()].unwrap();
            assert!(shoulder_right.x > 0.39);
            assert!(shoulder_right.y.abs() + shoulder_right.z.abs() < 1e-10);
        }
    }

    #[test]
    fn reflection_is_suspected_without_mutating_cameras() {
        let mut estimate = fixture();
        for frame in &mut estimate.points {
            for p in frame.iter_mut().flatten() {
                p.x = -p.x;
            }
        }
        let before = estimate.clone();
        assert_eq!(
            normalize(&mut estimate, 1.7),
            Err(BodyAnchoredGate::MirroredImageSuspected)
        );
        assert_eq!(estimate.models, before.models);
        assert_eq!(estimate.points, before.points);
    }

    #[test]
    fn bent_legs_and_missing_feet_do_not_establish_scale() {
        let mut bent = fixture();
        for frame in &mut bent.points {
            frame[Joint::LeftKnee.index()].as_mut().unwrap().z += 0.4;
            frame[Joint::RightKnee.index()].as_mut().unwrap().z += 0.4;
        }
        assert_eq!(
            normalize(&mut bent, 1.7),
            Err(BodyAnchoredGate::FloorUnobservable)
        );
        let mut missing = fixture();
        for frame in &mut missing.points {
            frame[Joint::LeftHeel.index()] = None;
            frame[Joint::RightHeel.index()] = None;
        }
        assert_eq!(
            normalize(&mut missing, 1.7),
            Err(BodyAnchoredGate::FloorUnobservable)
        );
    }

    #[test]
    fn inconsistent_floor_and_nonfinite_points_fail_closed() {
        let mut tilted = fixture();
        for frame in &mut tilted.points {
            frame[Joint::LeftHeel.index()].as_mut().unwrap().y += 0.1;
            frame[Joint::LeftFootTip.index()].as_mut().unwrap().y += 0.1;
        }
        assert_eq!(
            normalize(&mut tilted, 1.7),
            Err(BodyAnchoredGate::FloorUnobservable)
        );
        let mut invalid = fixture();
        invalid.points[0][Joint::LeftWrist.index()] = Some(Point3::new(f64::NAN, 0.0, 0.0));
        assert_eq!(
            normalize(&mut invalid, 1.7),
            Err(BodyAnchoredGate::DegenerateGeometry)
        );
    }

    #[test]
    fn floor_anchor_uses_low_contact_percentile_after_robust_fitting() {
        let mut contacts = Vec::new();
        for y in [-0.004, -0.002, 0.0, 0.002, 0.004] {
            for (x, z) in [(-0.12, -0.15), (-0.12, 0.06), (0.12, -0.15), (0.12, 0.06)] {
                contacts.push(Point3::new(x, y, z));
            }
        }
        let (center, up, _) = floor_plane(&contacts, Vec3::y(), 1.5912).unwrap();
        assert!((center.y + 0.004).abs() < 1e-10);
        assert!(up.dot(&Vec3::y()) > 1.0 - 1e-10);
    }

    #[test]
    fn independent_missing_head_leg_and_foot_evidence_remains_observable() {
        let mut estimate = fixture();
        estimate.points.extend(estimate.points.clone());
        for (i, frame) in estimate.points.iter_mut().enumerate() {
            // No frame has both complete legs or both complete feet. Ear and
            // foot evidence occur in disjoint time windows, with no filling.
            let missing_leg = if i % 2 == 0 {
                Joint::LeftKnee
            } else {
                Joint::RightKnee
            };
            let missing_heel = if i % 2 == 0 {
                Joint::LeftHeel
            } else {
                Joint::RightHeel
            };
            frame[missing_leg.index()] = None;
            frame[missing_heel.index()] = None;
            if i < 24 {
                frame[Joint::LeftEar.index()] = None;
                frame[Joint::RightEar.index()] = None;
            } else {
                frame[Joint::LeftHeel.index()] = None;
                frame[Joint::RightHeel.index()] = None;
            }
        }
        assert_eq!(evidence_counts(&estimate), [48, 24, 24]);
        let result = normalize(&mut estimate, 1.7).unwrap();
        assert_eq!(result.standing_frames, 48);
        assert_eq!(result.ear_frames, 24);
        assert_eq!(result.contact_frames, 24);
        assert!(result.scale_relative_mad < 1e-10);
    }

    #[test]
    fn each_evidence_family_needs_twelve_distinct_frames() {
        for family in 0..3 {
            let mut estimate = fixture();
            for frame in estimate.points.iter_mut().skip(11) {
                for joint in match family {
                    0 => [Joint::LeftKnee, Joint::RightKnee],
                    1 => [Joint::LeftEar, Joint::RightEar],
                    _ => [Joint::LeftHeel, Joint::RightHeel],
                } {
                    frame[joint.index()] = None;
                }
            }
            assert_eq!(
                normalize(&mut estimate, 1.7),
                Err(BodyAnchoredGate::FloorUnobservable)
            );
        }
    }

    #[test]
    fn visible_bent_leg_vetoes_other_straight_leg() {
        let mut estimate = fixture();
        for frame in &mut estimate.points {
            frame[Joint::LeftKnee.index()].as_mut().unwrap().z += 0.4;
        }
        assert_eq!(evidence_counts(&estimate), [0, 0, 0]);
        assert_eq!(
            normalize(&mut estimate, 1.7),
            Err(BodyAnchoredGate::FloorUnobservable)
        );
    }
}
