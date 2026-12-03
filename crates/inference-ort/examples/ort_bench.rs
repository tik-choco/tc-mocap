//! Synthetic local latency probe; does not capture or store camera data.

use mocap_capture::{Frame, PixelFormat};
use mocap_core::{CameraKey, DeviceId, HostTime, ImageSize, TimestampKind};
use mocap_inference::{PoseEstimator2D, Roi, roi::RoiConfig};
use mocap_inference_ort::{EstimatorConfig, ModelPaths, Provider, RtmPoseEstimator, RuntimeConfig};
use std::{error::Error, time::Instant};

fn percentile(sorted: &[f64], p: f64) -> f64 {
    sorted[((sorted.len() - 1) as f64 * p).ceil() as usize]
}

fn main() -> Result<(), Box<dyn Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if !(2..=4).contains(&args.len()) {
        return Err("usage: ort_bench MANIFEST WEIGHTS_DIR [N=100] [cuda|tensorrt|directml|cpu]; set MOCAP_ORT_DYLIB".into());
    }
    let n: usize = args
        .get(2)
        .map(|value| value.parse())
        .transpose()?
        .unwrap_or(100);
    if n == 0 {
        return Err("N must be positive".into());
    }
    let provider = match args.get(3).map(String::as_str).unwrap_or("cuda") {
        "cuda" => Provider::Cuda,
        "tensorrt" => Provider::TensorRtFp16,
        "directml" => Provider::DirectMl,
        "cpu" => Provider::Cpu,
        _ => return Err("unknown execution provider".into()),
    };
    let config = EstimatorConfig {
        runtime: RuntimeConfig {
            providers: vec![provider],
            forbid_cpu_fallback: provider != Provider::Cpu,
            ..Default::default()
        },
        pose: ModelPaths {
            manifest: args[0].clone().into(),
            weights_dir: args[1].clone().into(),
            output_names: vec![],
        },
        detector: None,
        roi: RoiConfig::default(),
        joint_threshold: 0.3,
        person_class: 0,
        detection_threshold: 0.5,
        nms_threshold: Some(0.5),
        association_iou: 0.2,
    };
    let construction = Instant::now();
    let mut estimator = RtmPoseEstimator::new(config)?;
    let construction_ms = construction.elapsed().as_secs_f64() * 1000.0;
    let size = ImageSize {
        width: 640,
        height: 480,
    };
    let mut frame = Frame {
        camera: CameraKey {
            device: DeviceId::LOCAL,
            index: 0,
        },
        sequence: 0,
        timestamp: HostTime(0),
        timestamp_kind: TimestampKind::Arrival,
        delivered_at: HostTime(0),
        size,
        format: PixelFormat::Rgb8,
        stride: size.width * 3,
        data: vec![127_u8; (size.width * size.height * 3) as usize].into(),
    };
    let roi = Roi {
        x: 0.0,
        y: 0.0,
        width: size.width as f32,
        height: size.height as f32,
    };
    let mut latencies = Vec::with_capacity(n);
    let mut inference_latencies = Vec::with_capacity(n);
    for sequence in 0..n {
        frame.sequence = sequence as u64;
        let start = Instant::now();
        let (_, timing) = estimator.estimate(&frame, Some(roi))?;
        latencies.push(start.elapsed().as_secs_f64() * 1000.0);
        inference_latencies.push(timing.inference_us as f64 / 1000.0);
    }
    latencies.sort_by(f64::total_cmp);
    inference_latencies.sort_by(f64::total_cmp);
    println!("EP: {}", estimator.info().execution_provider);
    println!("construction including verification: {construction_ms:.3} ms");
    println!(
        "session + first synthetic run (compile): {:.3} ms",
        estimator.first_run_time().as_secs_f64() * 1000.0
    );
    println!(
        "N={n}; end-to-end p50={:.3} ms p95={:.3} ms",
        percentile(&latencies, 0.5),
        percentile(&latencies, 0.95)
    );
    println!(
        "runtime p50={:.3} ms p95={:.3} ms",
        percentile(&inference_latencies, 0.5),
        percentile(&inference_latencies, 0.95)
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn percentile_uses_observed_upper_rank() {
        assert_eq!(percentile(&[1.0, 2.0, 3.0, 4.0, 5.0], 0.5), 3.0);
        assert_eq!(percentile(&[1.0, 2.0, 3.0, 4.0, 5.0], 0.95), 5.0);
        assert_eq!(percentile(&[2.0], 0.95), 2.0);
    }
}
