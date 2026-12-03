//! Exercise the core distortion functions through a local JSON boundary.
use std::io::{self, Read};

use mocap_core::Intrinsics;
use serde::Deserialize;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Input {
    intrinsics: Intrinsics,
    normalized_points: Vec<[f64; 2]>,
    pixels: Vec<[f64; 2]>,
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let mut json = String::new();
    io::stdin()
        .take(4 * 1024 * 1024)
        .read_to_string(&mut json)?;
    let input: Input = serde_json::from_str(&json)?;
    let distorted: Vec<_> = input
        .normalized_points
        .iter()
        .map(|p| input.intrinsics.distort_normalized(p[0], p[1]))
        .collect();
    let undistorted: Vec<_> = input
        .pixels
        .iter()
        .map(|p| input.intrinsics.undistort_pixel(p[0], p[1]))
        .collect();
    if !distorted
        .iter()
        .chain(&undistorted)
        .all(|p| p.iter().all(|v| v.is_finite()))
    {
        return Err("nonfinite result".into());
    }
    println!(
        "{}",
        serde_json::json!({"distorted": distorted, "undistorted": undistorted})
    );
    Ok(())
}

fn main() {
    if run().is_err() {
        eprintln!("Intrinsics check failed");
        std::process::exit(1);
    }
}
