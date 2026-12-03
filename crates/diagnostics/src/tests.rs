use super::*;
use mocap_core::DeviceId;

#[test]
fn histogram_quantiles_are_conservative_and_bounded() {
    let mut histogram = Histogram::default();
    assert_eq!(histogram.snapshot(), HistogramSnapshot::default());
    for i in 1..=100 {
        histogram.record(i);
    }
    let snapshot = histogram.snapshot();
    assert_eq!(snapshot.count, 100);
    assert_eq!(snapshot.min, 1);
    assert_eq!(snapshot.max, 100);
    assert_eq!(snapshot.mean, 50.5);
    for (actual, quantile) in [(50, snapshot.p50), (95, snapshot.p95), (99, snapshot.p99)] {
        assert!(quantile >= actual);
        assert!(quantile <= 2 * actual);
    }
}

#[test]
fn histogram_zero_and_full_integer_range_remain_finite() {
    let mut histogram = Histogram::default();
    histogram.record(0);
    assert_eq!(histogram.snapshot().p50, 0);
    histogram.record(u64::MAX);
    histogram.record(u64::MAX);
    assert_eq!(histogram.snapshot().p50, u64::MAX);
    assert!(histogram.snapshot().mean.is_finite());
    assert_eq!(histogram.snapshot().p99, u64::MAX);
}

#[test]
fn counter_saturates_without_wrapping() {
    let mut counter = Counter::default();
    counter.increment();
    assert_eq!(counter.value(), 1);
    counter.add(u64::MAX);
    counter.increment();
    assert_eq!(counter.value(), u64::MAX);
}

#[test]
fn rate_tracks_window_fps_idle_and_reversal() {
    let mut meter = RateMeter::default();
    assert_eq!(meter.rate(HostTime(0)), Some(0.0));
    for frame in 1..=60 {
        assert!(meter.tick(HostTime(frame * 1_000_000_000 / 60)));
    }
    assert_eq!(meter.rate(HostTime(1_000_000_000)), Some(60.0));
    assert_eq!(meter.rate(HostTime(2_000_000_000)), Some(0.0));
    assert!(!meter.tick(HostTime(0)));
    assert_eq!(meter.rate(HostTime(0)), None);
    assert!(RateMeter::new(0).is_none());
}

#[test]
fn rate_boundaries_bursts_and_extreme_timestamps() {
    let mut meter = RateMeter::new(100).unwrap();
    assert!(meter.tick(HostTime(i64::MIN)));
    assert_eq!(meter.rate(HostTime(i64::MIN + 99)), Some(10_000_000.0));
    assert_eq!(meter.rate(HostTime(i64::MIN + 100)), Some(0.0));
    assert!(meter.tick(HostTime(i64::MAX)));
    assert!(meter.tick(HostTime(i64::MAX)));
    assert_eq!(meter.rate(HostTime(i64::MAX)), Some(20_000_000.0));
    let mut bounded = RateMeter::default();
    for _ in 0..65_536 {
        assert!(bounded.tick(HostTime(0)));
    }
    assert!(!bounded.tick(HostTime(0)));
}

#[test]
fn stages_measure_independent_intervals_and_reject_false_exposure_claims() {
    let mut stages = StageLatency::default();
    for stage in [
        LatencyStage::CaptureToInference,
        LatencyStage::Inference,
        LatencyStage::Network,
        LatencyStage::Fusion,
        LatencyStage::OscSend,
    ] {
        assert!(stages.record(stage, HostTime(1_000), HostTime(2_000)));
        assert!(!stages.record(stage, HostTime(2_000), HostTime(1_000)));
    }
    for kind in [
        TimestampKind::MediaTimeline,
        TimestampKind::PresentationEstimate,
        TimestampKind::Driver,
        TimestampKind::Unknown,
        TimestampKind::Arrival,
    ] {
        assert!(!stages.record_sensor_to_osc(kind, HostTime(0), HostTime(60_000_000)));
    }
    assert!(stages.record_sensor_to_osc(TimestampKind::Sensor, HostTime(0), HostTime(60_000_000)));
    let snapshot = stages.snapshot();
    for histogram in [
        snapshot.capture_to_inference_ns,
        snapshot.inference_ns,
        snapshot.network_ns,
        snapshot.fusion_ns,
        snapshot.osc_send_ns,
    ] {
        assert_eq!(histogram.count, 1);
        assert_eq!(histogram.mean, 1_000.0);
    }
    assert_eq!(snapshot.sensor_to_osc_ns.count, 1);
    assert_eq!(snapshot.sensor_to_osc_ns.max, 60_000_000);
    assert!(stages.record(LatencyStage::Fusion, HostTime(i64::MIN), HostTime(i64::MAX)));
}

fn assert_closed_json(value: &serde_json::Value) {
    match value {
        serde_json::Value::Number(_) => {}
        serde_json::Value::Array(values) => values.iter().for_each(assert_closed_json),
        serde_json::Value::Object(values) => values.values().for_each(assert_closed_json),
        serde_json::Value::String(value) => assert!(matches!(
            value.as_str(),
            "Unsynced" | "Converging" | "Locked" | "Unreliable"
        )),
        _ => panic!("snapshot contained a nonnumeric or non-enum value"),
    }
}

#[test]
fn aggregate_json_contains_only_numbers_fixed_enums_and_numeric_ids() {
    let mut metrics = Metrics::default();
    let camera = CameraKey {
        device: DeviceId(7),
        index: 0,
    };
    metrics.camera_mut(camera).capture_rate.tick(HostTime(1));
    metrics.camera_mut(camera).dropped_frames.add(3);
    metrics.output_rate.tick(HostTime(1));
    let mut snapshot = metrics.snapshot(HostTime(1)).unwrap();
    assert_eq!(snapshot.cameras[0].camera, camera);
    assert_eq!(snapshot.cameras[0].dropped_frames, 3);
    assert_eq!(snapshot.output_fps, 1.0);
    snapshot.clocks.push(ClockMetricsSnapshot {
        clock: ClockId(2),
        quality: ClockHealth::Locked,
        rtt_ns: HistogramSnapshot::default(),
        uncertainty_ns: HistogramSnapshot::default(),
        resets: 1,
        rejected_samples: 0,
    });
    let value: serde_json::Value = serde_json::from_str(&snapshot.to_json().unwrap()).unwrap();
    assert_closed_json(&value);
    assert_eq!(value["cameras"][0]["camera"]["device"], 7);
    assert_eq!(value["clocks"][0]["quality"], "Locked");
    assert!(metrics.remove_camera(camera).is_some());
    assert!(metrics.snapshot(HostTime(1)).unwrap().cameras.is_empty());
    assert!(metrics.snapshot(HostTime(0)).is_none());
}

#[test]
fn json_rejects_nonfinite_numbers_in_manually_constructed_snapshots() {
    let mut metrics = Metrics::default();
    metrics.camera_mut(CameraKey {
        device: DeviceId(1),
        index: 0,
    });
    let mut snapshot = metrics.snapshot(HostTime(0)).unwrap();
    snapshot.output_fps = f64::NAN;
    assert!(snapshot.to_json().is_err());
    assert!(serde_json::to_string(&snapshot).is_err());
    snapshot.output_fps = 0.0;
    snapshot.cameras[0].stages.inference_ns.mean = f64::INFINITY;
    assert!(snapshot.to_json().is_err());
    assert!(serde_json::to_value(&snapshot).is_err());
}
