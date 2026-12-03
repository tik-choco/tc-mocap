//! Validate a local profile and print its canonical serde representation.
use mocap_calibration::profile::CalibrationProfile;

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let path = std::env::args()
        .nth(1)
        .ok_or("expected profile JSON path")?;
    let json = std::fs::read_to_string(path)?;
    let profile = CalibrationProfile::from_json(&json)?;
    let canonical = profile.to_json()?;
    let roundtrip = CalibrationProfile::from_json(&canonical)?;
    if profile != roundtrip {
        return Err("profile round-trip changed values".into());
    }
    println!("{canonical}");
    Ok(())
}

fn main() {
    if run().is_err() {
        eprintln!("Profile validation or serde round-trip failed");
        std::process::exit(1);
    }
}
