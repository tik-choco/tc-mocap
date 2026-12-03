use crate::DISCLAIMER;
use mocap_body_fusion::CameraFusionStats;
use mocap_core::{Pose3, TrackerRole, Vec3};
use serde::{Deserialize, Serialize};

/// Mean and nearest-rank p95; an empty distribution has no numeric values.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Distribution {
    pub samples: usize,
    pub mean: Option<f64>,
    pub p95: Option<f64>,
}

impl Distribution {
    /// Compute without interpolation or substituting zeros for missing samples.
    pub fn from_samples(values: &[f64]) -> Self {
        let mut sorted = values.to_vec();
        sorted.sort_by(f64::total_cmp);
        let n = sorted.len();
        Self {
            samples: n,
            mean: (n > 0).then(|| values.iter().sum::<f64>() / n as f64),
            p95: (n > 0).then(|| sorted[(0.95 * n as f64).ceil() as usize - 1]),
        }
    }
}

/// Errors and temporal stability for one stable tracker role.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RoleMetrics {
    pub role: TrackerRole,
    pub position_error_mm: Distribution,
    /// Error against the generator's original ankle-origin tracker, before origin reconciliation.
    pub native_synthetic_tracker_error_mm: Distribution,
    /// Fixed-axis quaternion error for hip or foot, including Degraded rotations.
    pub rotation_error_deg: Distribution,
    pub still_jitter_p95_mm: Option<f64>,
    pub planted_slide_10s_mm: Option<f64>,
    pub evaluated_samples: usize,
    pub missing_or_lost_samples: usize,
}

/// Registry eligibility counts, distinct from views actually used per joint.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct StateCounts {
    pub registered: usize,
    pub connected: usize,
    pub contributing: usize,
}

/// One sampled lifecycle state and fusion view count.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StateSample {
    pub time_s: f64,
    pub counts: StateCounts,
    pub max_joint_views: u8,
}

/// One missing-observation interval, measured from the last contributing frame.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GapMetrics {
    pub role: TrackerRole,
    pub last_observation_s: Option<f64>,
    pub degraded_after_ms: Option<f64>,
    pub lost_after_ms: Option<f64>,
    pub observation_returned_s: Option<f64>,
    pub recovery_ms: Option<f64>,
}

/// Consecutive-output displacement around a camera lifecycle event.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CameraJump {
    pub event: String,
    pub at_s: f64,
    pub max_jump_mm: Option<f64>,
    /// Available part of the one-second measurement window; may be truncated by replay end.
    pub observed_window_s: f64,
}

/// Accuracy improvement is never credited to injected faulty data.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FaultComparison {
    pub fault_window_position_mm: Distribution,
    pub excluded_camera_position_mm: Distribution,
    pub credited_as_improving_accuracy: bool,
}

/// Aggregate-only replay report, containing no joint coordinates or camera identifiers.
#[derive(Debug, Default, Clone, Serialize, Deserialize)]
pub struct CameraDiagnostics {
    /// Fixture order, not a device identifier.
    pub ordinal: usize,
    pub injected_frames: u64,
    pub altered_calibration_frames: u64,
    pub altered_timestamp_frames: u64,
    pub protocol_fault_rejections: u64,
    pub accepted_fault_frames: u64,
    pub total: CameraFusionStats,
    /// [fault start + 100 ms, fault end): old healthy buffers have expired.
    pub settled_fault_window: CameraFusionStats,
}

/// Aggregate-only replay report, containing no joint coordinates or camera identifiers.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Report {
    pub disclaimer: String,
    pub scenario: String,
    pub seed: u64,
    pub duration_s: f64,
    pub initial_output_warmup_s: f64,
    pub accuracy_start_s: f64,
    pub foot_reference_attachment_m: [f64; 3],
    pub build_profile: String,
    pub protocol_roundtrip: bool,
    pub fixed_transform: Pose3,
    pub target_applicability: String,
    pub machine_caveat: String,
    pub roles: Vec<RoleMetrics>,
    /// All eight sendable slots; extra roles use joint-position truth, not a fitted attachment.
    #[serde(default)]
    pub completion: Vec<CompletionMetrics>,
    pub fusion_step_ms: Distribution,
    pub accepted_frames: u64,
    pub protocol_rejections: u64,
    pub nan_rejections: u64,
    pub rate_rejections: u64,
    pub clock_rejections: u64,
    pub stale_epoch_rejections: u64,
    pub rejected_views: u64,
    pub swapped_frames: u64,
    pub max_joint_views: u8,
    /// MultiView, Monocular, Predicted, Inferred (existing indices preserved).
    pub mode_samples: [u64; 4],
    /// Good, Degraded and Lost counts during the accuracy measurement interval.
    pub quality_samples: [u64; 3],
    pub states: Vec<StateSample>,
    pub gaps: Vec<GapMetrics>,
    pub camera_jumps: Vec<CameraJump>,
    pub fault_comparison: Option<FaultComparison>,
    pub fusion_issues: Vec<String>,
    pub limitations: Vec<String>,
    pub camera_diagnostics: Vec<CameraDiagnostics>,
    /// First non-Lost, multi-view output for each tracker, measured from replay start.
    pub first_multiview_output_s: [Option<f64>; 3],
}

/// Partial-body availability and position accuracy after the declared accuracy warmup.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CompletionMetrics {
    pub role: TrackerRole,
    pub position_error_mm: Distribution,
    pub modes: [u64; 4],
    pub lost: u64,
}

/// Results from all named subcommands.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SuiteReport {
    pub disclaimer: String,
    pub reports: Vec<Report>,
}

impl SuiteReport {
    /// Human summary; full per-role and lifecycle metrics remain in JSON.
    pub fn summary_table(&self) -> String {
        let mut text = format!(
            "{DISCLAIMER}\nFusion time: local CPU wall time; no camera/GPU/VRChat hardware validation.\nHip/foot rotation errors include Degraded rotations; Hip uses the same fixed axes and transform as feet.\n\n| Scenario | Pos p95 mm (hip/L/R) | Hip rot mean/p95 deg | Foot rot p95 deg (L/R) | Fusion p95 ms | R/C/W final | Issues |\n|---|---|---|---|---|---|---|\n"
        );
        for r in &self.reports {
            let pos = r
                .roles
                .iter()
                .map(|v| number(v.position_error_mm.p95))
                .collect::<Vec<_>>()
                .join("/");
            let rot = r
                .roles
                .iter()
                .skip(1)
                .map(|v| number(v.rotation_error_deg.p95))
                .collect::<Vec<_>>()
                .join("/");
            let c = r.states.last().map(|s| s.counts).unwrap_or_default();
            let hip = r.roles.iter().find(|v| v.role == TrackerRole::Hip);
            text.push_str(&format!(
                "| {} | {} | {}/{} | {} | {} | {}/{}/{} | {} |\n",
                r.scenario,
                pos,
                number(hip.and_then(|v| v.rotation_error_deg.mean)),
                number(hip.and_then(|v| v.rotation_error_deg.p95)),
                rot,
                number(r.fusion_step_ms.p95),
                c.registered,
                c.connected,
                c.contributing,
                r.fusion_issues.len()
            ));
        }
        text
    }
}

fn number(v: Option<f64>) -> String {
    v.map_or_else(|| "n/a".into(), |v| format!("{v:.2}"))
}

pub(crate) struct PoseSample {
    pub at: f64,
    pub estimated: Vec3,
    pub truth: Vec3,
    pub planted: bool,
}

/// Separate true still intervals from turning/sliding and airborne poses.
pub(crate) fn stability(samples: &[Option<PoseSample>]) -> (Option<f64>, Option<f64>) {
    let mut intervals: Vec<Vec<&PoseSample>> = Vec::new();
    let mut current: Vec<&PoseSample> = Vec::new();
    for sample in samples {
        let continuous = match (current.last(), sample) {
            (Some(previous), Some(next)) => {
                (previous.truth - next.truth).norm() < 1e-6 && next.at - previous.at < 0.02
            }
            _ => false,
        };
        if !continuous && !current.is_empty() {
            intervals.push(std::mem::take(&mut current));
        }
        if let Some(sample) = sample {
            current.push(sample);
        }
    }
    if !current.is_empty() {
        intervals.push(current);
    }
    let mut jitter: Option<f64> = None;
    let mut slide: Option<f64> = None;
    for interval in intervals {
        let span = interval.last().map_or(0.0, |last| last.at - interval[0].at);
        if span < 0.5 {
            continue;
        }
        let centre = interval
            .iter()
            .fold(Vec3::zeros(), |sum, p| sum + p.estimated)
            / interval.len() as f64;
        let distances: Vec<_> = interval
            .iter()
            .map(|p| (p.estimated - centre).norm() * 1000.0)
            .collect();
        if let Some(p95) = Distribution::from_samples(&distances).p95 {
            jitter = Some(jitter.map_or(p95, |old| old.max(p95)));
        }
        if span + 1e-8 < 10.0 || !interval.iter().all(|p| p.planted) {
            continue;
        }
        let mut diameter: f64 = 0.0;
        for (i, left) in interval.iter().enumerate() {
            for right in &interval[i + 1..] {
                if right.at - left.at > 10.0 + 1e-8 {
                    break;
                }
                let d = right.estimated - left.estimated;
                diameter = diameter.max(d.x.hypot(d.z) * 1000.0);
            }
        }
        slide = Some(slide.map_or(diameter, |old| old.max(diameter)));
    }
    (jitter, slide)
}
