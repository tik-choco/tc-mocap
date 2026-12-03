//! Local JSON boundary for comparing the Rust PnP solver with reference tools.
use std::io::{self, Read};

use mocap_calibration::{pnp, quality::ReprojectionStatistics};
use mocap_core::{Intrinsics, Point3};
use nalgebra::Vector2;
use serde::Deserialize;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Input {
    intrinsics: Intrinsics,
    model_points: Vec<Point3>,
    image_points: Vec<Vector2<f64>>,
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let mut json = String::new();
    io::stdin()
        .take(4 * 1024 * 1024)
        .read_to_string(&mut json)?;
    let input: Input = serde_json::from_str(&json)?;
    let extrinsics = pnp::solve_pnp(&input.model_points, &input.image_points, &input.intrinsics)?;
    let residuals = pnp::reprojection_residuals(
        &input.model_points,
        &input.image_points,
        &input.intrinsics,
        extrinsics,
    )?;
    println!(
        "{}",
        serde_json::json!({
            "extrinsics": extrinsics,
            "residual_statistics": ReprojectionStatistics::from_residuals(&residuals)?,
            "rotation_matrix": extrinsics.rotation.to_rotation_matrix().matrix(),
        })
    );
    Ok(())
}

fn main() {
    if let Err(error) = run() {
        if let Some(error) = error.downcast_ref::<mocap_calibration::CalibrationError>() {
            eprintln!("PnP failed: {error}");
        } else {
            eprintln!("PnP failed: invalid JSON or local I/O failure");
        }
        std::process::exit(1);
    }
}
