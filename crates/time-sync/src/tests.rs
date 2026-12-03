use super::*;
use approx::assert_relative_eq;
use mocap_core::{ClockId, ClockMapping, HostTime, TimestampKind};

const CLOCK: ClockId = ClockId(1);

fn exchange(device_ns: i64, a: f64, b: f64, forward: i64, backward: i64) -> FourTimestampSample {
    let t1 = (a * device_ns as f64 + b).round() as i64;
    let t2 = ((t1 as f64 + forward as f64 - b) / a).round() as i64;
    let t3 = t2 + 10_000;
    let t4 = (a * t3 as f64 + b + backward as f64).round() as i64;
    FourTimestampSample {
        clock: CLOCK,
        t1: HostTime(t1),
        t2_ns: t2,
        t3_ns: t3,
        t4: HostTime(t4),
    }
}

fn fitted(a: f64, b: f64, forward: i64, backward: i64) -> (TimeSyncEstimator, ClockUpdate) {
    let mut estimator = TimeSyncEstimator::default();
    let mut last = None;
    for i in 1..=40 {
        last = Some(
            estimator
                .observe(exchange(i * 1_000_000_000, a, b, forward, backward))
                .unwrap(),
        );
    }
    (estimator, last.unwrap())
}

#[test]
fn four_timestamp_offset_and_rtt_exclude_processing() {
    let sample = FourTimestampSample {
        clock: CLOCK,
        t1: HostTime(1_000),
        t2_ns: 1_100,
        t3_ns: 1_300,
        t4: HostTime(1_400),
    };
    assert_eq!(
        sample.metrics(1_000).unwrap(),
        SampleMetrics {
            offset_ns: 0.0,
            rtt_ns: 200.0
        }
    );
    let biased = FourTimestampSample {
        t2_ns: 600,
        t3_ns: 800,
        ..sample
    };
    assert_eq!(biased.metrics(1_000).unwrap().offset_ns, 500.0);
}

#[test]
fn rejects_invalid_samples_and_extreme_integer_values_without_mutation() {
    let sample = exchange(1_000_000_000, 1.0, 0.0, 1_000_000, 1_000_000);
    let mut estimator = TimeSyncEstimator::default();
    let invalid = [
        FourTimestampSample {
            t4: HostTime(sample.t1.0 - 1),
            ..sample
        },
        FourTimestampSample {
            t3_ns: sample.t2_ns - 1,
            ..sample
        },
        FourTimestampSample {
            t3_ns: sample.t2_ns + 100_000_000,
            ..sample
        },
        FourTimestampSample {
            t4: HostTime(sample.t1.0 + 5_000_000_000),
            ..sample
        },
        FourTimestampSample {
            t1: HostTime(i64::MIN),
            t4: HostTime(i64::MAX),
            t2_ns: 0,
            t3_ns: 0,
            ..sample
        },
    ];
    for invalid in invalid {
        assert!(estimator.observe(invalid).is_err());
    }
    assert_eq!(
        estimator.estimate(CLOCK, HostTime(0)).quality,
        ClockQuality::Unsynced
    );
}

#[test]
fn offset_and_200_ppm_drift_lock() {
    for a in [1.0, 1.0002, 0.9998] {
        let (_, update) = fitted(a, 123_000_000.0, 2_000_000, 2_000_000);
        let mapping = update.estimate.mapping.unwrap();
        assert_eq!(update.estimate.quality, ClockQuality::Locked);
        assert!(!update.estimate.drift_excessive);
        assert_relative_eq!(mapping.a, a, epsilon = 1e-8);
        assert_relative_eq!(mapping.b_ns, 123_000_000.0, epsilon = 5.0);
        assert!(mapping.uncertainty_ns >= update.sample.rtt_ns / 2.0);
        let device = 35_000_000_000;
        let error = (mapping.to_host(device).0 as f64 - (a * device as f64 + 123_000_000.0)).abs();
        assert!(error <= mapping.uncertainty_ns);
    }
}

#[test]
fn asymmetric_delay_uncertainty_covers_true_error() {
    for (forward, backward) in [(1_000_000, 9_000_000), (9_000_000, 1_000_000)] {
        let (_, update) = fitted(1.0002, -50_000_000.0, forward, backward);
        let mapping = update.estimate.mapping.unwrap();
        let device = 20_000_000_000;
        let actual = 1.0002 * device as f64 - 50_000_000.0;
        let error = (mapping.to_host(device).0 as f64 - actual).abs();
        assert!(error > 3_900_000.0, "asymmetry must remain unobservable");
        assert!(mapping.uncertainty_ns >= 5_000_000.0);
        assert!(error <= mapping.uncertainty_ns);
    }
}

#[test]
fn low_rtt_selection_resists_jitter_and_outliers_in_a_bounded_window() {
    let mut estimator = TimeSyncEstimator::new(SyncConfig {
        window_size: 64,
        ..SyncConfig::default()
    })
    .unwrap();
    let mut last = None;
    for i in 1..=200 {
        let (forward, backward) = if i % 5 == 0 {
            (120_000_000, 30_000_000)
        } else {
            (2_000_000 + (i % 7) * 10_000, 3_000_000 + (i % 5) * 10_000)
        };
        last = Some(
            estimator
                .observe(exchange(
                    i * 1_000_000_000,
                    1.0002,
                    500_000_000.0,
                    forward,
                    backward,
                ))
                .unwrap(),
        );
    }
    let estimate = last.unwrap().estimate;
    let mapping = estimate.mapping.unwrap();
    assert_eq!(estimate.window_samples, 64);
    assert_eq!(estimate.selected_samples, 16);
    assert_eq!(estimate.quality, ClockQuality::Locked);
    assert_relative_eq!(mapping.a, 1.0002, epsilon = 5e-6);
    let actual = 1.0002 * 190e9 + 500_000_000.0;
    assert!((mapping.to_host(190_000_000_000).0 as f64 - actual).abs() <= mapping.uncertainty_ns);
}

#[test]
fn robust_fit_survives_a_low_rtt_bad_timestamp_but_exposes_residual_spread() {
    let mut estimator = TimeSyncEstimator::default();
    let mut last = None;
    for i in 1..=40 {
        let mut sample = exchange(
            i * 1_000_000_000,
            1.0002,
            200_000_000.0,
            2_000_000,
            2_000_000,
        );
        if i == 35 {
            sample.t2_ns += 10_000_000;
            sample.t3_ns += 10_000_000;
        }
        last = Some(estimator.observe(sample).unwrap());
    }
    let estimate = last.unwrap().estimate;
    assert_relative_eq!(estimate.mapping.unwrap().a, 1.0002, epsilon = 1e-8);
    assert!(estimate.residual_spread_ns > 9_000_000.0);
}

#[test]
fn zero_rtt_is_never_zero_uncertainty_and_excess_drift_is_unreliable() {
    let (_, zero) = fitted(1.0, 10.0, 0, 0);
    assert!(zero.estimate.mapping.unwrap().uncertainty_ns >= 1.0);
    let (_, drifting) = fitted(1.001, 10.0, 1_000_000, 1_000_000);
    assert!(drifting.estimate.drift_excessive);
    assert_eq!(drifting.estimate.quality, ClockQuality::Unreliable);
}

#[test]
fn backward_and_forward_clock_jumps_reset_only_the_affected_clock() {
    for jump in [-30_000_000_000, 5_000_000_000] {
        let (mut estimator, previous) = fitted(1.0, 0.0, 2_000_000, 2_000_000);
        let other = FourTimestampSample {
            clock: ClockId(2),
            ..exchange(40_000_000_000, 1.0, 0.0, 2_000_000, 2_000_000)
        };
        estimator.observe(other).unwrap();
        let mut sample = exchange(41_000_000_000, 1.0, 0.0, 2_000_000, 2_000_000);
        sample.t2_ns += jump;
        sample.t3_ns += jump;
        let update = estimator.observe(sample).unwrap();
        assert_eq!(update.event, Some(ClockEvent::Reset { clock: CLOCK }));
        assert_eq!(update.estimate.window_samples, 1);
        assert_eq!(update.estimate.quality, ClockQuality::Converging);
        assert_eq!(estimator.estimate(ClockId(2), sample.t4).window_samples, 1);
        assert_eq!(estimator.observe(other), Err(SyncError::StaleSample));
        let old = exchange(39_000_000_000, 1.0, 0.0, 2_000_000, 2_000_000);
        assert_eq!(estimator.observe(old), Err(SyncError::StaleSample));
        assert_eq!(estimator.estimate(CLOCK, sample.t4).window_samples, 1);
        assert_eq!(previous.event, None);
    }
}

#[test]
fn age_increases_uncertainty_and_explicit_reset_unsyncs() {
    let (mut estimator, update) = fitted(1.0, 0.0, 1_000_000, 1_000_000);
    let mapping = update.estimate.mapping.unwrap();
    let aged = estimator.estimate(CLOCK, HostTime(mapping.updated_at.0 + 11_000_000_000));
    assert_eq!(aged.quality, ClockQuality::Unreliable);
    assert!(aged.mapping.unwrap().uncertainty_ns >= mapping.uncertainty_ns + 5_500_000.0);
    assert_eq!(estimator.reset(CLOCK), ClockEvent::Reset { clock: CLOCK });
    assert_eq!(
        estimator.estimate(CLOCK, mapping.updated_at).quality,
        ClockQuality::Unsynced
    );
}

#[test]
fn rejects_invalid_estimator_configuration() {
    for config in [
        SyncConfig {
            window_size: 0,
            ..SyncConfig::default()
        },
        SyncConfig {
            low_rtt_fraction: f64::NAN,
            ..SyncConfig::default()
        },
        SyncConfig {
            low_rtt_fraction: 0.0,
            ..SyncConfig::default()
        },
        SyncConfig {
            lock_samples: 200,
            ..SyncConfig::default()
        },
        SyncConfig {
            max_uncertainty_ns: f64::INFINITY,
            ..SyncConfig::default()
        },
    ] {
        assert!(matches!(
            TimeSyncEstimator::new(config),
            Err(SyncError::InvalidConfig)
        ));
    }
}

fn media_mapping() -> (MediaTimelineEstimator, MediaTimelineMapping) {
    let mut estimator =
        MediaTimelineEstimator::new(ClockId(3), CLOCK, SyncConfig::default()).unwrap();
    for i in 1..=40 {
        estimator
            .observe(
                i as f64,
                (1.0002 * i as f64 * 1e9 + 7e9).round() as i64,
                100_000.0,
            )
            .unwrap();
    }
    let mapping = estimator.mapping(47_008_000_000).unwrap();
    (estimator, mapping)
}

#[test]
fn media_mapping_reuses_drift_fit_and_composes_uncertainty() {
    let (_, media) = media_mapping();
    assert_eq!(media.quality, ClockQuality::Locked);
    assert_relative_eq!(media.a, 1.0002, epsilon = 1e-10);
    assert_eq!(media.to_device(12.5).unwrap(), 19_502_500_000);
    let host = ClockMapping {
        clock: CLOCK,
        a: 1.0001,
        b_ns: 9e9,
        uncertainty_ns: 2e6,
        updated_at: HostTime(60_000_000_000),
    };
    let composed = media.compose(&host).unwrap();
    assert_eq!(composed.clock, ClockId(3));
    assert_relative_eq!(composed.a, 1.0001 * 1.0002);
    assert_relative_eq!(composed.uncertainty_ns, 2e6 + 1.0001 * media.uncertainty_ns);
    assert!(
        (composed.to_host(12_500_000_000).0 - host.to_host(media.to_device(12.5).unwrap()).0).abs()
            <= 1
    );
    assert_eq!(
        media.compose(&ClockMapping {
            clock: ClockId(99),
            ..host
        }),
        Err(SyncError::ClockMismatch)
    );
}

#[test]
fn media_restart_and_device_reset_invalidate_history() {
    let (mut estimator, _) = media_mapping();
    let reset = estimator.observe(0.0, 48_000_000_000, 100_000.0).unwrap();
    assert_eq!(reset.event, Some(ClockEvent::Reset { clock: ClockId(3) }));
    assert_eq!(reset.mapping.quality, ClockQuality::Converging);
    assert_eq!(reset.mapping.to_device(0.0).unwrap(), 48_000_000_000);
    assert_eq!(
        estimator.observe(1.0, 100_000_000, 100_000.0),
        Err(SyncError::StaleSample)
    );
    estimator.reset();
    assert_eq!(estimator.mapping(100_000_000), None);
    estimator.observe(0.0, 100_000_000, 100_000.0).unwrap();
}

#[test]
fn invalid_media_times_and_uncertainties_are_rejected() {
    let (mut estimator, _) = media_mapping();
    for seconds in [f64::NAN, f64::INFINITY, -1.0, 1e30] {
        assert!(seconds_to_nanos(seconds).is_err());
    }
    for uncertainty in [f64::NAN, f64::INFINITY, -1.0, 2e9] {
        assert!(
            estimator
                .observe(41.0, 48_000_000_000, uncertainty)
                .is_err()
        );
    }
}

fn frame_timestamp(kind: TimestampKind) -> FrameTimestamp {
    FrameTimestamp {
        clock: CLOCK,
        timestamp_ns: 40_000_000_000,
        kind,
        uncertainty_ns: 100_000.0,
    }
}

fn host_mapping() -> ClockMapping {
    ClockMapping {
        clock: CLOCK,
        a: 1.0,
        b_ns: 9e9,
        uncertainty_ns: 2e6,
        updated_at: HostTime(49_000_000_000),
    }
}

#[test]
fn timestamp_kinds_add_distinct_terms_and_arrival_is_unknown_latency() {
    let estimator = FrameTimeEstimator::default();
    let host = host_mapping();
    let mut uncertainties = Vec::new();
    for kind in [
        TimestampKind::Sensor,
        TimestampKind::Driver,
        TimestampKind::PresentationEstimate,
        TimestampKind::Unknown,
    ] {
        let estimate = estimator
            .estimate(frame_timestamp(kind), host.updated_at, Some(&host), None)
            .unwrap();
        assert_eq!(estimate.time, host.updated_at);
        assert_eq!(estimate.latency_unknown, kind == TimestampKind::Unknown);
        uncertainties.push(estimate.uncertainty_ns);
    }
    assert!(uncertainties.windows(2).all(|pair| pair[0] < pair[1]));
    assert_eq!(uncertainties[0], 3_100_000);
    let arrival = estimator
        .estimate(
            frame_timestamp(TimestampKind::Arrival),
            HostTime(50_000_000_000),
            None,
            None,
        )
        .unwrap();
    assert_eq!(arrival.time, HostTime(50_000_000_000));
    assert!(arrival.latency_unknown);
    assert!(arrival.uncertainty_ns >= 1_000_000_000);
}

#[test]
fn media_frame_uses_both_mappings_and_scales_source_uncertainty() {
    let (_, media) = media_mapping();
    let host = ClockMapping {
        updated_at: HostTime(56_008_000_000),
        ..host_mapping()
    };
    let estimator = FrameTimeEstimator::default();
    let timestamp = FrameTimestamp {
        clock: ClockId(3),
        timestamp_ns: 40_000_000_000,
        kind: TimestampKind::MediaTimeline,
        uncertainty_ns: 200_000.0,
    };
    let estimate = estimator
        .estimate(timestamp, host.updated_at, Some(&host), Some(&media))
        .unwrap();
    assert_eq!(estimate.time, host.updated_at);
    assert!(
        estimate.uncertainty_ns as f64
            >= 33e6 + host.uncertainty_ns + media.uncertainty_ns + 200_000.0 * media.a
    );
    assert!(!estimate.latency_unknown);
    assert_eq!(
        estimator.estimate(timestamp, host.updated_at, Some(&host), None),
        Err(SyncError::MissingMapping)
    );
}

#[test]
fn frame_mapping_validation_prevents_saturation_mismatch_and_stale_estimates() {
    let estimator = FrameTimeEstimator::default();
    let host = host_mapping();
    let timestamp = frame_timestamp(TimestampKind::Sensor);
    assert_eq!(
        estimator.estimate(timestamp, host.updated_at, None, None),
        Err(SyncError::MissingMapping)
    );
    assert_eq!(
        estimator.estimate(
            FrameTimestamp {
                clock: ClockId(2),
                ..timestamp
            },
            host.updated_at,
            Some(&host),
            None
        ),
        Err(SyncError::ClockMismatch)
    );
    assert_eq!(
        estimator.estimate(
            timestamp,
            HostTime(host.updated_at.0 + 20_000_000_000),
            Some(&host),
            None
        ),
        Err(SyncError::StaleMapping)
    );
    for invalid in [
        ClockMapping { a: 1.001, ..host },
        ClockMapping {
            uncertainty_ns: 0.0,
            ..host
        },
        ClockMapping {
            b_ns: f64::NAN,
            ..host
        },
        ClockMapping { a: 0.0, ..host },
    ] {
        assert!(
            estimator
                .estimate(timestamp, host.updated_at, Some(&invalid), None)
                .is_err()
        );
    }
    let overflow = FrameTimestamp {
        timestamp_ns: i64::MAX,
        ..timestamp
    };
    assert_eq!(
        estimator.estimate(overflow, host.updated_at, Some(&host), None),
        Err(SyncError::InvalidTimestamp)
    );
    assert!(
        FrameTimeEstimator::new(TimestampUncertainty {
            sensor_ns: -1,
            ..TimestampUncertainty::default()
        })
        .is_err()
    );
}
