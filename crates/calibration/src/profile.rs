use crate::{
    CalibrationError, Result, geometry,
    quality::{CriterionKind, QualityReport},
};
use mocap_core::{CameraKey, Extrinsics, ImageSize, Intrinsics};
use serde::{Deserialize, Serialize};

/// Calibration route; old profiles retain their board semantics.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CalibrationMethod {
    #[default]
    Board,
    VrAnchored,
    BodyAnchored,
}

/// A typed world binding prevents fusion of unrelated coordinate systems.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CalibrationWorld {
    #[default]
    BoardFloor,
    Vr,
    BodyFloor,
}

/// Runtime supplying the VR coordinate system used for calibration.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum VrSource {
    #[default]
    VrchatOsc,
    Steamvr,
}

impl VrSource {
    /// Device-local correspondence bound for the head (index 0) or a wrist.
    pub fn offset_limit_m(self, device: usize) -> f64 {
        match (device, self) {
            (0, _) => 0.2,
            (_, Self::VrchatOsc) => 0.15,
            (_, Self::Steamvr) => 0.25,
        }
    }
}

/// Numeric solver evidence only; raw observations are never persisted.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BodyAnchoredMetadata {
    /// Low-confidence world established from monocular evidence.
    #[serde(default)]
    pub monocular: bool,
    /// Unknown focal length fell back to the documented field-of-view prior.
    #[serde(default)]
    pub assumed_fov: bool,
    /// Camera registered against an existing body-floor world.
    #[serde(default)]
    pub incremental: bool,
    pub space_id: String,
    pub height_m: f64,
    pub lag_s: f64,
    pub training: crate::body_anchored::BodyPixelResiduals,
    pub holdout: crate::body_anchored::BodyPixelResiduals,
    pub focal_relative_std: Option<f64>,
    pub world: crate::body_anchored::BodyWorldConfidence,
    pub confidence: crate::vr_anchored::CalibrationConfidence,
    pub passed: bool,
}

/// Solver evidence and time/device bindings; contains no recorded observations.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct VrAnchoredMetadata {
    #[serde(default)]
    pub vr_source: VrSource,
    pub space_id: String,
    pub lag_s: f64,
    pub offsets_m: [mocap_core::Vec3; 3],
    pub training: crate::vr_anchored::PixelResiduals,
    pub holdout: crate::vr_anchored::PixelResiduals,
    pub focal_std_px: f64,
    pub principal_std_px: [f64; 2],
    pub lag_std_s: f64,
    pub conditioning_ratio: f64,
    pub confidence: crate::vr_anchored::CalibrationConfidence,
    pub cross_camera: Option<crate::vr_anchored::MetricResiduals>,
    pub passed: bool,
}

/// Exact active sensor crop; all-zero crop does not mean unknown or full image.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct Crop {
    pub x: u32,
    pub y: u32,
    pub width: u32,
    pub height: u32,
}

/// Focus setting bound to calibration; autofocus needs stricter runtime monitoring.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum FocusCondition {
    Manual { distance_m: f64 },
    Locked { setting_id: String },
    Auto,
    Unknown,
}

/// Exact camera geometry settings supplied by capture/configuration integration.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CameraConfiguration {
    pub camera: CameraKey,
    pub lens_id: String,
    pub resolution: ImageSize,
    pub crop: Crop,
    pub focus: FocusCondition,
}

impl CameraConfiguration {
    pub(crate) fn validate(&self) -> Result<()> {
        if self.lens_id.is_empty()
            || self.resolution.width == 0
            || self.resolution.height == 0
            || self.crop.width == 0
            || self.crop.height == 0
            || self.crop.x.checked_add(self.crop.width).is_none()
            || self.crop.y.checked_add(self.crop.height).is_none()
        {
            return Err(CalibrationError::InvalidInput("camera configuration"));
        }
        match &self.focus {
            FocusCondition::Manual { distance_m }
                if distance_m.is_finite() && *distance_m > 0.0 =>
            {
                Ok(())
            }
            FocusCondition::Locked { setting_id } if !setting_id.is_empty() => Ok(()),
            FocusCondition::Auto => Ok(()),
            _ => Err(CalibrationError::InvalidInput("invalid or unknown focus")),
        }
    }
}

/// Locally persisted geometry, validated quality, and caller-supplied date.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CalibrationProfile {
    #[serde(default)]
    pub method: CalibrationMethod,
    #[serde(default)]
    pub world: CalibrationWorld,
    /// VR input used to fit a VR-world profile.
    #[serde(default)]
    pub vr_source: VrSource,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vr_anchored: Option<VrAnchoredMetadata>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub body_anchored: Option<BodyAnchoredMetadata>,
    pub configuration: CameraConfiguration,
    pub intrinsics: Intrinsics,
    pub extrinsics: Extrinsics,
    pub quality: QualityReport,
    pub created_at: String,
}

/// Reasons that a saved calibration cannot be reused.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ProfileMismatch {
    Device,
    Lens,
    Resolution,
    Crop,
    Focus,
    InvalidProfile,
}

impl CalibrationProfile {
    /// Check numeric validity, quality status, settings, and an RFC3339 date.
    pub fn validate(&self) -> Result<()> {
        self.configuration.validate()?;
        geometry::check_intrinsics(&self.intrinsics)?;
        let scale = self.intrinsics.size.height as f64 / 720.0;
        let pixels_valid = self
            .quality
            .validation_reprojection
            .as_ref()
            .is_some_and(|s| s.median_px <= 2.0 * scale && s.p95_px <= 5.0 * scale);
        let limits_valid = self.quality.criteria.iter().all(|c| match c.kind {
            CriterionKind::ReprojectionMedian => c.limit <= 2.0 * scale,
            CriterionKind::ReprojectionP95 => c.limit <= 5.0 * scale,
            _ => true,
        });
        if self.configuration.resolution != self.intrinsics.size
            || !self
                .extrinsics
                .translation
                .iter()
                .chain(self.extrinsics.rotation.coords.iter())
                .all(|v| v.is_finite())
            || (self.extrinsics.rotation.norm() - 1.0).abs() > 1e-6
            || !match (self.method, self.world, &self.vr_anchored) {
                (CalibrationMethod::Board, CalibrationWorld::BoardFloor, None) => {
                    self.body_anchored.is_none()
                        && self.quality.all_passed()
                        && pixels_valid
                        && limits_valid
                }
                (CalibrationMethod::VrAnchored, CalibrationWorld::Vr, Some(v)) => {
                    self.body_anchored.is_none()
                        && self.vr_source == v.vr_source
                        && self.validate_vr(v)
                }
                (CalibrationMethod::BodyAnchored, CalibrationWorld::BodyFloor, None) => self
                    .body_anchored
                    .as_ref()
                    .is_some_and(|v| self.validate_body(v)),
                _ => false,
            }
            || !valid_rfc3339(&self.created_at)
        {
            return Err(CalibrationError::InvalidInput("calibration profile"));
        }
        Ok(())
    }

    fn validate_vr(&self, v: &VrAnchoredMetadata) -> bool {
        let cfg = crate::vr_anchored::VrAnchoredConfig::default();
        let residuals_valid = |p: &crate::vr_anchored::PixelResiduals| {
            p.samples.iter().all(|n| *n >= cfg.min_samples_per_device)
                && [p.median_px, p.p95_px, p.rms_px]
                    .iter()
                    .chain(p.device_median_px.iter())
                    .chain(p.device_p95_px.iter())
                    .all(|x| x.is_finite() && *x >= 0.0)
                && p.median_px <= p.p95_px
                && p.median_px <= cfg.max_median_px
                && p.p95_px <= cfg.max_p95_px
        };
        v.passed
            && self.quality.passed
            && !v.space_id.is_empty()
            && v.space_id.len() <= 128
            && v.lag_s.is_finite()
            && v.lag_s.abs() <= 0.2
            && v.lag_std_s.is_finite()
            && v.lag_std_s >= 0.0
            && v.offsets_m.iter().enumerate().all(|(i, o)| {
                o.iter().all(|x| x.is_finite()) && o.norm() <= v.vr_source.offset_limit_m(i)
            })
            && residuals_valid(&v.training)
            && residuals_valid(&v.holdout)
            && v.conditioning_ratio.is_finite()
            && v.conditioning_ratio >= cfg.min_condition_ratio
            && v.focal_std_px.is_finite()
            && v.focal_std_px >= 0.0
            && v.principal_std_px
                .iter()
                .all(|x| x.is_finite() && *x >= 0.0)
            && v.cross_camera.as_ref().is_none_or(|m| {
                m.rms_m.is_finite()
                    && m.p95_m.is_finite()
                    && m.rms_m >= 0.0
                    && m.p95_m >= 0.0
                    && m.rms_m <= cfg.max_cross_rms_m
                    && m.p95_m <= cfg.max_cross_p95_m
            })
    }

    fn validate_body(&self, v: &BodyAnchoredMetadata) -> bool {
        let cfg = crate::body_anchored::BodyAnchoredConfig::default();
        let pixels = |p: &crate::body_anchored::BodyPixelResiduals| {
            p.samples >= 60
                && p.frames >= 8
                && p.failed <= p.samples / 10
                && [p.median_px, p.p95_px, p.rms_px]
                    .iter()
                    .all(|x| x.is_finite() && *x >= 0.0)
                && p.median_px <= p.p95_px
                && p.median_px <= cfg.max_median_px
                && p.p95_px <= cfg.max_p95_px
        };
        v.passed
            && self.quality.passed
            && !v.space_id.is_empty()
            && v.space_id.len() <= 128
            && v.height_m.is_finite()
            && (0.9..=2.3).contains(&v.height_m)
            && v.lag_s.is_finite()
            && v.lag_s.abs() <= 0.1
            && match v.focal_relative_std {
                Some(s) => s.is_finite() && (0.0..=cfg.max_focal_relative_std).contains(&s),
                None => v.monocular && !v.incremental,
            }
            && (!v.assumed_fov || v.monocular)
            && pixels(&v.training)
            && pixels(&v.holdout)
            && v.world.standing_frames >= 12
            && v.world.ear_frames >= 12
            && v.world.contact_frames >= 12
            && v.world.scale_relative_mad <= 0.04
            && v.world.up_spread_deg <= 15.0
            && (0.65..=1.000_000_001).contains(&v.world.facing_concentration)
            && v.world.anthropometric_ratio > 0.0
            && (v.monocular
                == (v.confidence
                    == crate::vr_anchored::CalibrationConfidence::SingleCameraUnverified))
            && [
                v.world.scale_relative_mad,
                v.world.floor_mad_m,
                v.world.up_spread_deg,
                v.world.facing_concentration,
                v.world.anthropometric_ratio,
            ]
            .iter()
            .all(|x| x.is_finite() && *x >= 0.0)
    }

    /// Construct a body-floor profile only from an accepted complete solve.
    pub fn from_body_anchored(
        configuration: CameraConfiguration,
        camera: &crate::body_anchored::BodyCameraCalibration,
        report: &crate::body_anchored::BodyAnchoredReport,
        height_m: f64,
        created_at: &str,
        space_id: &str,
    ) -> Result<Self> {
        if !report.passed
            || !report.failed_gates.is_empty()
            || report.cameras.is_empty()
            || (report.cameras.len() < 2
                && !report.monocular
                && report.method != "body_floor_registration_v1")
            || configuration.camera != camera.camera
            || !report.cameras.contains(camera)
        {
            return Err(CalibrationError::InvalidInput(
                "body calibration did not pass",
            ));
        }
        let profile = Self {
            method: CalibrationMethod::BodyAnchored,
            world: CalibrationWorld::BodyFloor,
            vr_source: VrSource::default(),
            vr_anchored: None,
            body_anchored: Some(BodyAnchoredMetadata {
                monocular: report.monocular,
                assumed_fov: report.assumed_fov,
                incremental: report.method == "body_floor_registration_v1",
                space_id: space_id.into(),
                height_m,
                lag_s: camera.lag_s,
                training: camera.training.clone(),
                holdout: camera.holdout.clone(),
                focal_relative_std: camera.focal_relative_std,
                world: report
                    .world
                    .clone()
                    .ok_or(CalibrationError::InvalidInput("body floor evidence"))?,
                confidence: report.confidence,
                passed: report.passed,
            }),
            configuration,
            intrinsics: camera.model.intrinsics,
            extrinsics: camera.model.extrinsics,
            quality: QualityReport {
                passed: true,
                validation_reprojection: None,
                criteria: Vec::new(),
            },
            created_at: created_at.into(),
        };
        profile.validate()?;
        Ok(profile)
    }

    /// Construct only from an accepted solver result, without inventing board gates.
    pub fn from_vr_anchored(
        configuration: CameraConfiguration,
        camera: &crate::vr_anchored::CameraCalibration,
        report: &crate::vr_anchored::VrAnchoredReport,
        created_at: &str,
        space_id: &str,
    ) -> Result<Self> {
        if !report.passed
            || !report.failed_gates.is_empty()
            || configuration.camera != camera.camera
            || !report.cameras.contains(camera)
        {
            return Err(CalibrationError::InvalidInput(
                "VR calibration did not pass",
            ));
        }
        let profile = Self {
            method: CalibrationMethod::VrAnchored,
            world: CalibrationWorld::Vr,
            vr_source: report.vr_source,
            body_anchored: None,
            vr_anchored: Some(VrAnchoredMetadata {
                vr_source: report.vr_source,
                space_id: space_id.into(),
                lag_s: camera.lag_s,
                offsets_m: report.offsets_m,
                training: camera.training.clone(),
                holdout: camera.holdout.clone(),
                focal_std_px: camera.focal_std_px,
                principal_std_px: camera.principal_std_px,
                lag_std_s: camera.lag_std_s,
                conditioning_ratio: report.conditioning_ratio,
                confidence: report.confidence,
                cross_camera: report.cross_camera.clone(),
                passed: report.passed,
            }),
            configuration,
            intrinsics: camera.model.intrinsics,
            extrinsics: camera.model.extrinsics,
            quality: QualityReport {
                passed: true,
                validation_reprojection: None,
                criteria: Vec::new(),
            },
            created_at: created_at.into(),
        };
        profile.validate()?;
        Ok(profile)
    }

    /// Any geometry mismatch requires recalibration; reconnect still needs validation.
    pub fn check_current(
        &self,
        current: &CameraConfiguration,
    ) -> std::result::Result<(), Vec<ProfileMismatch>> {
        let mut reasons = Vec::new();
        if self.validate().is_err() || current.validate().is_err() {
            reasons.push(ProfileMismatch::InvalidProfile);
        }
        if self.configuration.camera != current.camera {
            reasons.push(ProfileMismatch::Device);
        }
        if self.configuration.lens_id != current.lens_id {
            reasons.push(ProfileMismatch::Lens);
        }
        if self.configuration.resolution != current.resolution {
            reasons.push(ProfileMismatch::Resolution);
        }
        if self.configuration.crop != current.crop {
            reasons.push(ProfileMismatch::Crop);
        }
        if self.configuration.focus != current.focus {
            reasons.push(ProfileMismatch::Focus);
        }
        if reasons.is_empty() {
            Ok(())
        } else {
            Err(reasons)
        }
    }

    /// Serialize only a valid profile; no images or joint observations are stored.
    pub fn to_json(&self) -> Result<String> {
        self.validate()?;
        serde_json::to_string_pretty(self)
            .map_err(|_| CalibrationError::InvalidInput("profile JSON"))
    }

    /// Deserialize and validate before allowing reuse.
    pub fn from_json(json: &str) -> Result<Self> {
        let profile: Self = serde_json::from_str(json)
            .map_err(|_| CalibrationError::InvalidInput("profile JSON"))?;
        profile.validate()?;
        Ok(profile)
    }
}

fn valid_rfc3339(value: &str) -> bool {
    let b = value.as_bytes();
    if b.len() < 20
        || !value.is_ascii()
        || b[4] != b'-'
        || b[7] != b'-'
        || b[10] != b'T'
        || b[13] != b':'
        || b[16] != b':'
    {
        return false;
    }
    let number = |start: usize, end: usize| -> Option<u32> {
        if b[start..end].iter().all(u8::is_ascii_digit) {
            value[start..end].parse().ok()
        } else {
            None
        }
    };
    let (Some(year), Some(month), Some(day), Some(hour), Some(minute), Some(second)) = (
        number(0, 4),
        number(5, 7),
        number(8, 10),
        number(11, 13),
        number(14, 16),
        number(17, 19),
    ) else {
        return false;
    };
    if year == 0 || !(1..=12).contains(&month) || hour > 23 || minute > 59 || second > 60 {
        return false;
    }
    let leap = year % 4 == 0 && (year % 100 != 0 || year % 400 == 0);
    let days = [
        31,
        if leap { 29 } else { 28 },
        31,
        30,
        31,
        30,
        31,
        31,
        30,
        31,
        30,
        31,
    ];
    if day == 0 || day > days[month as usize - 1] {
        return false;
    }
    let mut pos = 19;
    if b[pos] == b'.' {
        pos += 1;
        let start = pos;
        while pos < b.len() && b[pos].is_ascii_digit() {
            pos += 1;
        }
        if pos == start {
            return false;
        }
    }
    if pos + 1 == b.len() && b[pos] == b'Z' {
        return true;
    }
    if pos + 6 != b.len() || !matches!(b[pos], b'+' | b'-') || b[pos + 3] != b':' {
        return false;
    }
    matches!((number(pos + 1, pos + 3), number(pos + 4, pos + 6)), (Some(h), Some(m)) if h <= 23 && m <= 59)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn legacy_profiles_default_to_board_world_and_mixed_method_world_is_rejected() {
        use crate::quality::{Criterion, CriterionKind, ReprojectionStatistics};
        use CriterionKind::*;
        use mocap_core::*;
        let size = ImageSize {
            width: 1280,
            height: 720,
        };
        let p = CalibrationProfile {
            method: Default::default(),
            world: Default::default(),
            vr_source: Default::default(),
            vr_anchored: None,
            body_anchored: None,
            configuration: CameraConfiguration {
                camera: CameraKey {
                    device: DeviceId(1),
                    index: 0,
                },
                lens_id: "fixed-lens".into(),
                resolution: size,
                crop: Crop {
                    x: 0,
                    y: 0,
                    width: 1280,
                    height: 720,
                },
                focus: FocusCondition::Manual { distance_m: 2.0 },
            },
            intrinsics: Intrinsics {
                size,
                fx: 900.0,
                fy: 900.0,
                cx: 640.0,
                cy: 360.0,
                distortion: Distortion::default(),
                revision: 1,
            },
            extrinsics: Extrinsics::identity(),
            created_at: "2026-01-01T00:00:00Z".into(),
            quality: QualityReport {
                passed: true,
                validation_reprojection: Some(
                    ReprojectionStatistics::from_residuals(&[0.0; 32]).expect("statistics"),
                ),
                criteria: [
                    ReprojectionMedian,
                    ReprojectionP95,
                    FitFrameCount,
                    ValidationFrameCount,
                    Coverage,
                    DepthRange,
                    ViewingAngleSpread,
                    PositiveDepth,
                    ImageBounds,
                    StableCenter,
                    StableRotation,
                    StabilitySubsets,
                    ObservationTimeSpan,
                ]
                .map(|kind| Criterion {
                    kind,
                    passed: true,
                    measured: Some(1.0),
                    limit: 1.0,
                })
                .to_vec(),
            },
        };
        let mut value = serde_json::to_value(&p).expect("profile JSON");
        let object = value.as_object_mut().expect("object");
        object.remove("method");
        object.remove("world");
        object.remove("vr_anchored");
        let restored =
            CalibrationProfile::from_json(&value.to_string()).expect("legacy board profile");
        assert_eq!(restored, p);
        let mut mixed = restored.clone();
        mixed.world = CalibrationWorld::Vr;
        assert!(mixed.validate().is_err());
        let mut body = restored.clone();
        body.method = CalibrationMethod::BodyAnchored;
        body.world = CalibrationWorld::BodyFloor;
        body.quality = QualityReport {
            passed: true,
            validation_reprojection: None,
            criteria: vec![],
        };
        let residuals = crate::body_anchored::BodyPixelResiduals {
            samples: 120,
            frames: 12,
            failed: 0,
            unavailable: 0,
            median_px: 1.0,
            p95_px: 2.0,
            rms_px: 1.2,
        };
        body.body_anchored = Some(BodyAnchoredMetadata {
            monocular: false,
            assumed_fov: false,
            incremental: false,
            space_id: "synthetic-body-fixture".into(),
            height_m: 1.7,
            lag_s: 0.02,
            training: residuals.clone(),
            holdout: residuals,
            focal_relative_std: Some(0.01),
            world: crate::body_anchored::BodyWorldConfidence {
                standing_frames: 12,
                ear_frames: 12,
                contact_frames: 12,
                scale_relative_mad: 0.01,
                floor_mad_m: 0.01,
                up_spread_deg: 1.0,
                facing_concentration: 0.9,
                anthropometric_ratio: 0.936,
            },
            confidence: crate::vr_anchored::CalibrationConfidence::TwoCameraConsistencyOnly,
            passed: true,
        });
        let encoded = body.to_json().expect("body profile");
        assert_eq!(
            CalibrationProfile::from_json(&encoded).expect("body roundtrip"),
            body
        );
        assert!(encoded.contains("\"body_anchored\""));
        assert!(encoded.contains("\"body_floor\""));
        let mut legacy = serde_json::to_value(&body).expect("body JSON");
        let metadata = legacy["body_anchored"].as_object_mut().expect("metadata");
        metadata.remove("monocular");
        metadata.remove("assumed_fov");
        metadata.remove("incremental");
        assert_eq!(
            CalibrationProfile::from_json(&legacy.to_string()).expect("old body profile"),
            body
        );
        let mut mono = body.clone();
        let metadata = mono.body_anchored.as_mut().expect("body metadata");
        metadata.monocular = true;
        metadata.assumed_fov = true;
        metadata.focal_relative_std = None;
        metadata.confidence = crate::vr_anchored::CalibrationConfidence::SingleCameraUnverified;
        assert!(mono.validate().is_ok());
        mono.body_anchored
            .as_mut()
            .expect("body metadata")
            .monocular = false;
        assert!(mono.validate().is_err());
        body.world = CalibrationWorld::BoardFloor;
        assert!(body.validate().is_err());
        body.world = CalibrationWorld::BodyFloor;
        body.body_anchored.as_mut().unwrap().height_m = f64::NAN;
        assert!(body.validate().is_err());
        mixed = restored;
        mixed.method = CalibrationMethod::VrAnchored;
        assert!(mixed.validate().is_err());
    }

    #[test]
    fn dates_require_valid_calendar_time_and_timezone() {
        for value in ["2024-02-29T23:59:59Z", "2026-10-07T12:00:00.1-05:30"] {
            assert!(valid_rfc3339(value));
        }
        for value in [
            "",
            "2026-02-29T12:00:00Z",
            "2026-10-07T24:00:00Z",
            "2026-10-07T12:60:00Z",
            "2026-10-07T12:00:00",
            "2026-10-07T12:00:00+24:00",
            "2026-10-07T12:00:00+09:60",
            "2026-10-07T12:00:00.",
            "2026-10-07T12:00:00.Z",
        ] {
            assert!(!valid_rfc3339(value), "accepted invalid timestamp");
        }
    }
}
