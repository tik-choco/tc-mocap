//! Seeded, local-only motion and fault fixtures. No I/O or recording is performed.
//!
//! Tracker rotations use the internal axes: +X right, +Y up, -Z forward.
//! Identity is a standing subject facing -Z; foot origins are ankle joints.

pub mod detail;
pub mod faults;
pub mod motion;
pub mod observe;
pub mod rig;
pub mod scenario;
pub mod skeleton;
pub mod vr;

/// An invalid synthetic fixture configuration.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ConfigError(pub &'static str);

impl std::fmt::Display for ConfigError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.0)
    }
}

impl std::error::Error for ConfigError {}

pub(crate) fn bounded(value: f64, min: f64, max: f64) -> bool {
    value.is_finite() && (min..=max).contains(&value)
}

pub(crate) fn noise(rng: &mut impl rand::Rng, sigma: f64) -> f64 {
    if sigma == 0.0 {
        return 0.0;
    }
    // Box-Muller, avoiding a zero logarithm without another dependency.
    let u = 1.0 - rng.random::<f64>();
    sigma * (-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * rng.random::<f64>()).cos()
}
