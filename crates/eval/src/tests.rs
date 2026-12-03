use super::*;
use mocap_core::{Pose3, Vec3};

fn check(name: &str) -> Report {
    let report = evaluate(name, &EvalOptions::default()).expect("replay");
    assert_eq!(report.disclaimer, DISCLAIMER);
    assert!(report.accepted_frames > 0);
    assert!(report.fusion_step_ms.samples > 0);
    assert!(report.max_joint_views <= 4);
    for role in &report.roles {
        assert_eq!(role.rotation_error_deg.samples, role.evaluated_samples);
        assert!(role.rotation_error_deg.mean.is_some_and(f64::is_finite));
        assert!(role.position_error_mm.mean.is_none_or(f64::is_finite));
        assert!(
            role.rotation_error_deg
                .p95
                .is_none_or(|v| (0.0..=180.0).contains(&v))
        );
        assert!(role.evaluated_samples + role.missing_or_lost_samples > 0);
    }
    for state in &report.states {
        assert!(state.counts.contributing <= state.counts.connected);
        assert!(state.counts.connected <= state.counts.registered);
    }
    if let Some(comparison) = &report.fault_comparison {
        assert!(!comparison.credited_as_improving_accuracy);
        assert!(comparison.excluded_camera_position_mm.samples > 0);
    }
    report
}

macro_rules! fixture_test {
    ($test:ident, $name:literal) => {
        #[test]
        fn $test() {
            check($name);
        }
    };
}
fixture_test!(standing_2, "standing-2");
fixture_test!(walking_2, "walking-2");
fixture_test!(turning_2, "turning-2");
fixture_test!(foot_lift_2, "foot-lift-2");
fixture_test!(jump_2, "jump-2");
fixture_test!(walking_4, "walking-4");
fixture_test!(turning_4, "turning-4");
fixture_test!(foot_lift_4, "foot-lift-4");
fixture_test!(jump_4, "jump-4");
fixture_test!(bad_calibration, "bad-calibration");
fixture_test!(unsynchronised, "unsynchronised");
fixture_test!(mirrored_person, "mirrored-person");
fixture_test!(lr_swap, "lr-swap");
fixture_test!(clock_reset, "clock-reset");
fixture_test!(walking_1, "walking-1");
fixture_test!(walking_3, "walking-3");

#[test]
fn partial_body_scenarios_report_inferred_torso_and_never_send_hidden_legs() {
    use mocap_core::TrackerRole;
    for name in [
        "seated-upper-body-1cam",
        "seated-upper-body-2cam",
        "occluded-legs",
    ] {
        let report = evaluate(name, &EvalOptions::default()).expect("partial replay");
        for role in [
            TrackerRole::Hip,
            TrackerRole::Chest,
            TrackerRole::LeftElbow,
            TrackerRole::RightElbow,
        ] {
            let result = report
                .completion
                .iter()
                .find(|r| r.role == role)
                .expect("role metrics");
            assert!(result.position_error_mm.samples > 0, "{name}: {role:?}");
            assert!(result.position_error_mm.p95.expect("error").is_finite());
            if role == TrackerRole::Hip {
                assert!(
                    result.position_error_mm.p95.expect("torso error")
                        < if name.ends_with("1cam") { 250.0 } else { 80.0 }
                );
            }
            if role == TrackerRole::Hip || role == TrackerRole::Chest {
                assert!(result.modes[3] > 0);
            }
        }
        for role in [
            TrackerRole::LeftFoot,
            TrackerRole::RightFoot,
            TrackerRole::LeftKnee,
            TrackerRole::RightKnee,
        ] {
            let result = report
                .completion
                .iter()
                .find(|r| r.role == role)
                .expect("role metrics");
            assert_eq!(result.position_error_mm.samples, 0, "{name}: {role:?}");
            assert!(result.lost > 0);
        }
    }
}

#[test]
fn standing_4() {
    let r = check("standing-4");
    for role in r.roles {
        assert!(role.position_error_mm.p95.expect("positions") < 40.0);
        assert!(role.rotation_error_deg.mean.expect("rotation mean") < 10.0);
        assert!(role.rotation_error_deg.p95.expect("rotation p95") < 20.0);
        // The new send gate starts at 1.1 s and needs 0.3 s continuous evidence.
        assert_eq!(role.missing_or_lost_samples, 9);
        if role.role != mocap_core::TrackerRole::Hip {
            assert!(role.still_jitter_p95_mm.expect("still interval") < 20.0);
            assert!(role.planted_slide_10s_mm.expect("ten seconds") < 40.0);
        }
    }
}

#[test]
fn monocular() {
    let r = check("monocular");
    assert!(r.target_applicability.starts_with("Monocular"));
    assert_eq!(r.mode_samples[0], 0);
    assert!(r.mode_samples[1] > 0);
    assert_eq!(r.quality_samples[0], 0);
    assert!(r.quality_samples[1] > 0);
    assert!(r.roles[0].position_error_mm.p95.expect("hip") < 70.0);
}

#[test]
fn walking_settling_and_static_foot_rotation_remain_bounded() {
    for name in ["walking-2", "walking-4"] {
        let r = check(name);
        for role in &r.roles[1..] {
            assert!(role.still_jitter_p95_mm.expect("includes causal settling") < 18.0);
            assert!(role.position_error_mm.p95.expect("moving and still") < 38.0);
        }
    }
    let standing = check("standing-4");
    for role in &standing.roles[1..] {
        assert!(role.rotation_error_deg.p95.expect("rotation") < 4.0);
    }
}

#[test]
fn camera_stall() {
    let r = check("camera-stall");
    for role in &r.roles[1..] {
        assert!(role.rotation_error_deg.p95.expect("rotation") < 20.0);
    }
    for gap in r.gaps {
        // Explicit holds are Degraded as soon as the nearest-observation window expires.
        assert!((79.999..=100.001).contains(&gap.degraded_after_ms.expect("degraded")));
        assert!((299.999..=316.668).contains(&gap.lost_after_ms.expect("lost")));
        assert!((300.0..450.0).contains(&gap.recovery_ms.expect("recovery")));
    }
}

#[test]
fn reconnect() {
    let r = check("reconnect");
    assert!(r.states.iter().any(|s| s.counts.connected == 3));
    assert_eq!(r.states.last().expect("states").counts.connected, 4);
    assert!(r.camera_jumps.iter().any(|j| j.event == "leave"));
    assert!(
        r.camera_jumps
            .iter()
            .any(|j| j.event == "rejoin/revalidation")
    );
    assert!(r.camera_jumps.iter().any(|j| j.event == "validated-join"));
}

#[test]
fn frame_flood() {
    assert!(check("frame-flood").rate_rejections > 0);
}

#[test]
fn nan_frames() {
    assert!(check("nan-frames").nan_rejections > 0);
}

#[test]
fn cold_start() {
    let r = check("cold-start");
    for first in r.first_multiview_output_s {
        assert!((0.3..0.5).contains(&first.expect("startup")));
    }
    for role in r.roles {
        assert_eq!(role.missing_or_lost_samples, 0);
        assert!(role.position_error_mm.p95.expect("accuracy") < 15.0);
    }
}

#[test]
fn moving_tracker_latency_regressions() {
    for views in [2, 4] {
        for (motion, bound) in [("walking", 50.0), ("foot-lift", 22.0), ("jump", 30.0)] {
            let r = check(&format!("{motion}-{views}"));
            for role in r.roles {
                assert_eq!(role.missing_or_lost_samples, 9);
                assert!(role.position_error_mm.p95.expect("position") < bound);
            }
        }
    }
}

#[test]
fn fault_injection_and_per_camera_rejections_are_visible() {
    for name in ["bad-calibration", "unsynchronised", "mirrored-person"] {
        let r = check(name);
        let faulty = &r.camera_diagnostics[0];
        assert_eq!(faulty.injected_frames, 30);
        assert!(faulty.accepted_fault_frames > 0);
        let window = faulty.settled_fault_window;
        match name {
            "bad-calibration" => {
                assert_eq!(faulty.altered_calibration_frames, 30);
                assert!(window.validation_rejections > 0);
                assert_eq!(window.contributed_views, 0);
            }
            "unsynchronised" => {
                assert_eq!(faulty.altered_timestamp_frames, 30);
                assert!(window.unavailable_estimates > 0);
                assert_eq!(window.contributed_views, 0);
            }
            _ => {
                assert!(window.swapped_frames > 0);
                assert!(window.consensus_rejections > 0);
                assert!(window.contributed_views < window.selected_views);
            }
        }
        assert!(
            r.camera_diagnostics[1..]
                .iter()
                .all(|d| d.settled_fault_window.contributed_views > 0)
        );
    }
}

#[test]
fn load_32() {
    let r = check("load-32");
    assert_eq!(r.max_joint_views, 4);
    assert!(r.states.iter().any(|s| s.counts
        == StateCounts {
            registered: 32,
            connected: 31,
            contributing: 31
        }));
    assert_eq!(
        r.states.last().expect("states").counts,
        StateCounts {
            registered: 32,
            connected: 32,
            contributing: 32
        }
    );
}

#[test]
fn fixed_transform_does_not_align_away_error() {
    let r = evaluate(
        "standing-4",
        &EvalOptions {
            protocol_roundtrip: false,
            fixed_transform: Pose3 {
                position: Vec3::new(1.0, 0.0, 0.0),
                ..Pose3::identity()
            },
            ..EvalOptions::default()
        },
    )
    .expect("replay");
    for role in r.roles {
        assert!(role.position_error_mm.mean.expect("positions") > 900.0);
    }
}

#[test]
fn hip_rotation_error_detects_a_fixed_half_turn_and_appears_in_summary() {
    let r = evaluate(
        "standing-4",
        &EvalOptions {
            fixed_transform: Pose3 {
                rotation: mocap_core::Quat::from_axis_angle(&Vec3::y_axis(), std::f64::consts::PI),
                ..Pose3::identity()
            },
            ..EvalOptions::default()
        },
    )
    .expect("replay");
    let hip = r
        .roles
        .iter()
        .find(|r| r.role == mocap_core::TrackerRole::Hip)
        .expect("hip");
    let mean = hip.rotation_error_deg.mean.expect("mean");
    let p95 = hip.rotation_error_deg.p95.expect("p95");
    assert!(mean > 170.0 && p95 > 170.0);
    let summary = SuiteReport {
        disclaimer: DISCLAIMER.into(),
        reports: vec![r],
    }
    .summary_table();
    assert!(summary.contains("Hip rot mean/p95 deg"));
    assert!(summary.contains(&format!("{mean:.2}/{p95:.2}")));
}

#[test]
fn turning_hip_and_feet_match_the_same_ground_truth_axes() {
    let r = check("turning-4");
    for role in r.roles {
        assert!(role.rotation_error_deg.mean.expect("mean") < 10.0);
        assert!(role.rotation_error_deg.p95.expect("p95") < 20.0);
    }
}

#[test]
fn nearest_rank_and_empty_distribution() {
    assert_eq!(Distribution::from_samples(&[]).p95, None);
    let values: Vec<_> = (1..=100).map(f64::from).collect();
    let d = Distribution::from_samples(&values);
    assert_eq!(d.mean, Some(50.5));
    assert_eq!(d.p95, Some(95.0));
}

#[test]
fn malformed_fixture_and_transform_fail_cleanly() {
    assert!(scenario("missing").is_err());
    assert!(
        evaluate(
            "standing-4",
            &EvalOptions {
                fixed_transform: Pose3 {
                    position: Vec3::new(f64::NAN, 0.0, 0.0),
                    ..Pose3::identity()
                },
                ..EvalOptions::default()
            }
        )
        .is_err()
    );
}

#[test]
fn stability_requires_complete_true_still_interval() {
    use crate::metrics::{PoseSample, stability};
    let mut samples: Vec<_> = (0..=600)
        .map(|i| {
            Some(PoseSample {
                at: i as f64 / 60.0,
                estimated: Vec3::new(i as f64 * 0.00001, 0.0, 0.0),
                truth: Vec3::zeros(),
                planted: true,
            })
        })
        .collect();
    let (_, slide) = stability(&samples);
    assert!((slide.expect("complete window") - 6.0).abs() < 1e-8);
    samples[300] = None;
    assert_eq!(stability(&samples).1, None);
    for p in samples.iter_mut().flatten() {
        p.truth.x = p.at;
    }
    assert_eq!(stability(&samples), (None, None));
}

#[test]
#[ignore = "diagnostic policy ablation; run in release with nocapture"]
fn policy_ablation() {
    for name in [
        "walking-4",
        "foot-lift-4",
        "jump-4",
        "cold-start",
        "camera-stall",
    ] {
        for policy in ["default", "no-contact", "no-smoothing"] {
            let mut options = EvalOptions::default();
            match policy {
                "no-contact" => options.fusion_config.contact.enter_duration_s = 100.0,
                "no-smoothing" => options.fusion_config.filter_min_cutoff_hz = 1000.0,
                _ => {}
            }
            let report = evaluate(name, &options).expect("ablation");
            println!(
                "{name} {policy}: position p95 {:?}; rotation p95 {:?}; missing {:?}",
                report
                    .roles
                    .iter()
                    .map(|r| r.position_error_mm.p95)
                    .collect::<Vec<_>>(),
                report
                    .roles
                    .iter()
                    .map(|r| r.rotation_error_deg.p95)
                    .collect::<Vec<_>>(),
                report
                    .roles
                    .iter()
                    .map(|r| r.missing_or_lost_samples)
                    .collect::<Vec<_>>()
            );
        }
    }
}
