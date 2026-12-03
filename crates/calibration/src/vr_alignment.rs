use crate::{CalibrationError, Result, geometry};
use mocap_core::{Mat3, Point3, Pose3, Quat, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::HashSet;

/// Metric rigid transform between two right-handed spaces, without scale.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RigidTransform {
    pub rotation: Quat,
    pub translation: Vec3,
}

impl RigidTransform {
    /// Transform a point from source to destination space.
    pub fn transform_point(&self, point: &Point3) -> Point3 {
        Point3::from(self.rotation * point.coords + self.translation)
    }
    /// Reverse the source and destination spaces.
    pub fn inverse(&self) -> Self {
        let rotation = self.rotation.inverse();
        Self {
            rotation,
            translation: -(rotation * self.translation),
        }
    }
}

/// Kabsch fit and metric residual lengths for the supplied correspondences.
#[derive(Debug, Clone)]
pub struct RigidFit {
    pub transform: RigidTransform,
    pub residuals_m: Vec<f64>,
}

/// Estimate a proper rigid transform from at least three non-collinear points.
pub fn estimate_rigid_transform(source: &[Point3], destination: &[Point3]) -> Result<RigidFit> {
    if source.len() != destination.len() {
        return Err(CalibrationError::InvalidInput("rigid correspondences"));
    }
    let (sc, _, _) = geometry::principal(source)?;
    let (dc, _, _) = geometry::principal(destination)?;
    let covariance = source
        .iter()
        .zip(destination)
        .fold(Mat3::zeros(), |a, (s, d)| {
            a + (d.coords - dc) * (s.coords - sc).transpose()
        });
    let rotation = geometry::nearest_rotation(covariance)?;
    let transform = RigidTransform {
        rotation,
        translation: dc - rotation * sc,
    };
    let residuals_m = source
        .iter()
        .zip(destination)
        .map(|(s, d)| (transform.transform_point(s) - d).norm())
        .collect();
    Ok(RigidFit {
        transform,
        residuals_m,
    })
}

/// Contact tip offset in the controller's local RH frame, measured separately.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ControllerTip {
    pub offset_m: Vec3,
    pub offset_uncertainty_m: f64,
}

/// Several controller poses while touching one known board-world point.
#[derive(Debug, Clone)]
pub struct ContactPoint {
    pub id: u32,
    pub world_point: Point3,
    pub controller_samples: Vec<Pose3>,
}

/// Trimmed contact mean and measured scatter; coordinates are never logged.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ContactStatistics {
    pub id: u32,
    pub samples: usize,
    pub retained_samples: usize,
    pub retained_spread_p95_m: f64,
    pub all_sample_spread_p95_m: f64,
}

/// Acceptance limits for contact scatter and independently checked alignment.
#[derive(Debug, Clone, Copy)]
pub struct AlignmentConfig {
    pub min_samples_per_point: usize,
    pub max_contact_spread_m: f64,
    pub max_fit_residual_m: f64,
    pub max_validation_residual_m: f64,
}

impl Default for AlignmentConfig {
    fn default() -> Self {
        Self {
            min_samples_per_point: 3,
            max_contact_spread_m: 0.01,
            max_fit_residual_m: 0.01,
            max_validation_residual_m: 0.02,
        }
    }
}

/// World-to-VR alignment with separate validation residuals and tip metadata.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AlignmentReport {
    #[serde(default)]
    pub vr_source: crate::profile::VrSource,
    pub world_to_vr: RigidTransform,
    pub tip: ControllerTip,
    pub contacts: Vec<ContactStatistics>,
    pub fit_residuals_m: Vec<f64>,
    pub validation_residuals_m: Vec<f64>,
    pub passed: bool,
}

fn contact_mean(
    contact: &ContactPoint,
    tip: ControllerTip,
    minimum: usize,
) -> Result<(Point3, ContactStatistics)> {
    if contact.controller_samples.len() < minimum
        || !geometry::finite_points(&[contact.world_point])
    {
        return Err(CalibrationError::InvalidInput("contact samples"));
    }
    let points: Vec<_> = contact
        .controller_samples
        .iter()
        .map(|p| {
            if !p
                .position
                .iter()
                .chain(p.rotation.coords.iter())
                .all(|v| v.is_finite())
                || (p.rotation.norm() - 1.0).abs() > 1e-6
            {
                return Err(CalibrationError::InvalidInput("controller pose"));
            }
            Ok(Point3::from(p.position + p.rotation * tip.offset_m))
        })
        .collect::<Result<_>>()?;
    let median = Vec3::from_fn(|axis, _| {
        geometry::percentile(&points.iter().map(|p| p[axis]).collect::<Vec<_>>(), 0.5)
    });
    let distances: Vec<_> = points.iter().map(|p| (p.coords - median).norm()).collect();
    let d50 = geometry::percentile(&distances, 0.5);
    let mad = geometry::percentile(
        &distances
            .iter()
            .map(|d| (d - d50).abs())
            .collect::<Vec<_>>(),
        0.5,
    );
    let cutoff = d50 + (4.5 * mad).max(0.002);
    let retained: Vec<_> = points
        .iter()
        .zip(&distances)
        .filter(|(_, d)| **d <= cutoff)
        .map(|(p, _)| *p)
        .collect();
    if retained.len() < minimum {
        return Err(CalibrationError::InvalidInput(
            "insufficient stable contact samples",
        ));
    }
    let mean = retained.iter().fold(Vec3::zeros(), |a, p| a + p.coords) / retained.len() as f64;
    let all: Vec<_> = points.iter().map(|p| (p.coords - mean).norm()).collect();
    let scatter: Vec<_> = retained.iter().map(|p| (p.coords - mean).norm()).collect();
    Ok((
        Point3::from(mean),
        ContactStatistics {
            id: contact.id,
            samples: points.len(),
            retained_samples: retained.len(),
            retained_spread_p95_m: geometry::percentile(&scatter, 0.95),
            all_sample_spread_p95_m: geometry::percentile(&all, 0.95),
        },
    ))
}

/// Fit using contact means, then check distinct held-out contact point(s).
pub fn align_to_vr(
    fit: &[ContactPoint],
    validation: &[ContactPoint],
    tip: ControllerTip,
    config: AlignmentConfig,
) -> Result<AlignmentReport> {
    if fit.len() < 3
        || validation.is_empty()
        || config.min_samples_per_point < 3
        || !tip.offset_m.iter().all(|v| v.is_finite())
        || !tip.offset_uncertainty_m.is_finite()
        || tip.offset_uncertainty_m < 0.0
        || ![
            config.max_contact_spread_m,
            config.max_fit_residual_m,
            config.max_validation_residual_m,
        ]
        .iter()
        .all(|v| v.is_finite() && *v > 0.0)
    {
        return Err(CalibrationError::InvalidInput("alignment inputs"));
    }
    let mut ids = HashSet::new();
    let all: Vec<_> = fit.iter().chain(validation).collect();
    for (i, point) in all.iter().enumerate() {
        if !ids.insert(point.id)
            || all[..i]
                .iter()
                .any(|p| (p.world_point - point.world_point).norm() < 1e-6)
        {
            return Err(CalibrationError::ValidationOverlap);
        }
    }
    let contacts = all
        .iter()
        .map(|c| contact_mean(c, tip, config.min_samples_per_point))
        .collect::<Result<Vec<_>>>()?;
    let world: Vec<_> = fit.iter().map(|p| p.world_point).collect();
    let vr: Vec<_> = contacts[..fit.len()].iter().map(|c| c.0).collect();
    let alignment = estimate_rigid_transform(&world, &vr)?;
    let validation_residuals_m: Vec<_> = validation
        .iter()
        .zip(&contacts[fit.len()..])
        .map(|(p, c)| (alignment.transform.transform_point(&p.world_point) - c.0).norm())
        .collect();
    let passed = contacts.iter().all(|c| {
        c.1.retained_spread_p95_m + tip.offset_uncertainty_m <= config.max_contact_spread_m
    }) && alignment
        .residuals_m
        .iter()
        .all(|v| *v + tip.offset_uncertainty_m <= config.max_fit_residual_m)
        && validation_residuals_m
            .iter()
            .all(|v| *v + tip.offset_uncertainty_m <= config.max_validation_residual_m);
    Ok(AlignmentReport {
        vr_source: Default::default(),
        world_to_vr: alignment.transform,
        tip,
        contacts: contacts.into_iter().map(|c| c.1).collect(),
        fit_residuals_m: alignment.residuals_m,
        validation_residuals_m,
        passed,
    })
}
