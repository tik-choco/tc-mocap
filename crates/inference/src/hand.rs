//! Per-hand crop tracking and conservative whole-body/refinement selection.

use crate::Roi;
use mocap_core::{DetailObservation2D, DetailPoint, HandSide, ImageSize, Joint, Observation2D};

/// Smoothed source-image crops, reset immediately when wrist evidence is lost.
#[derive(Default)]
pub struct HandRois {
    rois: [Option<Roi>; 2],
}

impl HandRois {
    /// Forget the previous camera/person's crops.
    pub fn reset(&mut self) {
        self.rois = [None; 2];
    }

    /// Build an unpadded square; preprocessing applies the shared 1.25 padding.
    pub fn update(
        &mut self,
        side: HandSide,
        joints: &[Observation2D],
        details: &[DetailObservation2D],
        size: ImageSize,
    ) -> Option<Roi> {
        let next = hand_roi(side, joints, details, size);
        let smoothed = next.map(|new| match self.rois[side.index()] {
            Some(old) if crate::postprocess::iou(old, new) > 0.1 => Roi {
                x: (old.x + new.x) * 0.5,
                y: (old.y + new.y) * 0.5,
                width: (old.width + new.width) * 0.5,
                height: (old.height + new.height) * 0.5,
            },
            _ => new,
        });
        self.rois[side.index()] = smoothed;
        smoothed
    }
}

fn valid(u: f32, v: f32, score: f32, size: ImageSize) -> bool {
    score.is_finite()
        && score >= 0.3
        && u.is_finite()
        && v.is_finite()
        && (0.0..size.width as f32).contains(&u)
        && (0.0..size.height as f32).contains(&v)
}

/// Select a crop from confident hand points, otherwise wrist and forearm direction.
pub fn hand_roi(
    side: HandSide,
    joints: &[Observation2D],
    details: &[DetailObservation2D],
    size: ImageSize,
) -> Option<Roi> {
    let (wrist, elbow) = match side {
        HandSide::Left => (Joint::LeftWrist, Joint::LeftElbow),
        HandSide::Right => (Joint::RightWrist, Joint::RightElbow),
    };
    let wrist = joints
        .iter()
        .find(|p| p.joint == wrist && valid(p.u, p.v, p.score, size))?;
    let points: Vec<_> = details
        .iter()
        .filter(|p| {
            p.point.hand_point().is_some_and(|(s, _)| s == side) && valid(p.u, p.v, p.score, size)
        })
        .collect();
    let (cx, cy, edge) = if points.len() >= 4 {
        let min_u = points.iter().map(|p| p.u).fold(wrist.u, f32::min);
        let max_u = points.iter().map(|p| p.u).fold(wrist.u, f32::max);
        let min_v = points.iter().map(|p| p.v).fold(wrist.v, f32::min);
        let max_v = points.iter().map(|p| p.v).fold(wrist.v, f32::max);
        (
            (min_u + max_u) * 0.5,
            (min_v + max_v) * 0.5,
            (max_u - min_u).max(max_v - min_v),
        )
    } else {
        let elbow = joints
            .iter()
            .find(|p| p.joint == elbow && valid(p.u, p.v, p.score, size))?;
        let dx = wrist.u - elbow.u;
        let dy = wrist.v - elbow.v;
        (wrist.u + dx * 0.25, wrist.v + dy * 0.25, 0.9 * dx.hypot(dy))
    };
    // Pixel thresholds are conservative design values, not measured accuracy gates.
    if !edge.is_finite() || edge < 12.0 || edge > size.width.min(size.height) as f32 * 0.6 {
        return None;
    }
    Some(Roi {
        x: cx - edge * 0.5,
        y: cy - edge * 0.5,
        width: edge,
        height: edge,
    })
}

/// Replace a hand only when its 21-point mean score improves (missing = zero).
pub fn select_refined(
    details: &mut Vec<DetailObservation2D>,
    side: HandSide,
    refined: &[DetailObservation2D],
) {
    let belongs = |p: &&DetailObservation2D| p.point.hand_point().is_some_and(|(s, _)| s == side);
    let mean = |points: &[DetailObservation2D]| {
        points
            .iter()
            .filter(belongs)
            .filter(|p| p.score.is_finite() && p.score >= 0.0)
            .map(|p| p.score)
            .sum::<f32>()
            / 21.0
    };
    let candidates: Vec<_> = refined
        .iter()
        .filter(|p| p.u.is_finite() && p.v.is_finite() && p.score.is_finite() && p.score >= 0.0)
        .filter_map(|p| {
            Some(DetailObservation2D {
                point: DetailPoint::hand(side, p.point.hand_point()?.1)?,
                ..*p
            })
        })
        .collect();
    if mean(&candidates) > mean(details) {
        details.retain(|p| p.point.hand_point().is_none_or(|(s, _)| s != side));
        details.extend(candidates);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::preprocess::roi_affine;
    fn joint(joint: Joint, u: f32, v: f32) -> Observation2D {
        Observation2D {
            joint,
            u,
            v,
            score: 0.8,
            visibility: None,
        }
    }
    #[test]
    fn crop_fallback_round_trip_and_loss() {
        let joints = [
            joint(Joint::LeftElbow, 100.0, 200.0),
            joint(Joint::LeftWrist, 200.0, 200.0),
        ];
        let size = ImageSize {
            width: 640,
            height: 480,
        };
        let mut tracker = HandRois::default();
        let roi = tracker.update(HandSide::Left, &joints, &[], size).unwrap();
        assert_eq!(roi.width, 90.0);
        let affine = roi_affine(roi, 256, 256, 1.25).unwrap();
        let inv = affine.inverse().unwrap();
        for (u, v) in [(0.0, 0.0), (128.0, 128.0), (255.0, 255.0)] {
            let (x, y) = affine.transform(u, v);
            let (a, b) = inv.transform(x, y);
            assert!((u - a).abs() < 0.001 && (v - b).abs() < 0.001);
        }
        assert!(tracker.update(HandSide::Left, &[], &[], size).is_none());
        assert!(hand_roi(HandSide::Right, &joints, &[], size).is_none());
    }
    #[test]
    fn selection_is_per_anatomical_hand_and_uses_missing_as_zero() {
        let points = |score| {
            (0..21)
                .map(|i| DetailObservation2D {
                    point: DetailPoint::hand(HandSide::Left, i).unwrap(),
                    u: 30.0 + i as f32,
                    v: 40.0,
                    score,
                })
                .collect::<Vec<_>>()
        };
        let mut whole = points(0.7);
        let baseline = whole.clone();
        select_refined(&mut whole, HandSide::Left, &points(0.6));
        assert_eq!(whole, baseline);
        select_refined(&mut whole, HandSide::Left, &points(0.8));
        assert_eq!(whole, points(0.8));
        select_refined(&mut whole, HandSide::Right, &points(0.9));
        assert_eq!(whole.len(), 42);
        assert_eq!(whole[21].point.index(), 21);
        select_refined(&mut whole, HandSide::Left, &points(1.0)[..1]);
        assert_eq!(whole.len(), 42);
    }
}
