use mocap_core::{DetailObservation2D, DetailPoint, HandSide, ImageSize, Joint, Observation2D};
use mocap_inference::hand::{HandRois, hand_roi};

#[test]
fn hand_bounds_reject_tiny_huge_and_low_wrist_and_smooth_valid_crops() {
    let size = ImageSize {
        width: 640,
        height: 480,
    };
    let wrist = Observation2D {
        joint: Joint::LeftWrist,
        u: 200.0,
        v: 200.0,
        score: 0.9,
        visibility: None,
    };
    let points = |edge| {
        (0..4)
            .map(|i| DetailObservation2D {
                point: DetailPoint::hand(HandSide::Left, i).unwrap(),
                u: 200.0 + i as f32 * edge / 3.0,
                v: 200.0,
                score: 0.8,
            })
            .collect::<Vec<_>>()
    };
    assert!(hand_roi(HandSide::Left, &[wrist], &points(3.0), size).is_none());
    assert!(hand_roi(HandSide::Left, &[wrist], &points(350.0), size).is_none());
    assert!(
        hand_roi(
            HandSide::Left,
            &[Observation2D {
                score: 0.2,
                ..wrist
            }],
            &points(30.0),
            size
        )
        .is_none()
    );
    let mut tracker = HandRois::default();
    let first = tracker
        .update(HandSide::Left, &[wrist], &points(30.0), size)
        .unwrap();
    let shifted: Vec<_> = points(30.0)
        .iter()
        .map(|p| DetailObservation2D { u: p.u + 4.0, ..*p })
        .collect();
    let second = tracker
        .update(
            HandSide::Left,
            &[Observation2D { u: 204.0, ..wrist }],
            &shifted,
            size,
        )
        .unwrap();
    assert!((second.x - first.x - 2.0).abs() < 0.001);
    tracker.reset();
    assert_eq!(
        tracker
            .update(
                HandSide::Left,
                &[Observation2D { u: 204.0, ..wrist }],
                &shifted,
                size
            )
            .unwrap()
            .x,
        first.x + 4.0
    );
}
