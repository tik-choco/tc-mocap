use mocap_synthetic_input::{
    ConfigError,
    faults::{Fault, FaultKind, InvalidValues},
    motion::{Foot, Motion},
    rig::{Resolution, ring},
    scenario::ScenarioDescription,
};

/// CLI subcommands, with independent replay tests for each fixture.
pub const SCENARIOS: &[&str] = &[
    "standing-2",
    "walking-2",
    "turning-2",
    "foot-lift-2",
    "jump-2",
    "standing-4",
    "walking-4",
    "turning-4",
    "foot-lift-4",
    "jump-4",
    "monocular",
    "bad-calibration",
    "unsynchronised",
    "mirrored-person",
    "lr-swap",
    "camera-stall",
    "reconnect",
    "clock-reset",
    "frame-flood",
    "nan-frames",
    "load-32",
    "cold-start",
    "seated-upper-body-1cam",
    "seated-upper-body-2cam",
    "occluded-legs",
    "walking-1",
    "walking-3",
];

/// Build a seed-complete fixture with 1 px Gaussian observation noise.
pub fn scenario(name: &str) -> Result<ScenarioDescription, ConfigError> {
    if !SCENARIOS.contains(&name) {
        return Err(ConfigError("unknown evaluation scenario"));
    }
    let count = if matches!(name, "monocular" | "walking-1" | "seated-upper-body-1cam") {
        1
    } else if name == "walking-3" {
        3
    } else if name == "load-32" {
        32
    } else if name.ends_with("-2") || name == "seated-upper-body-2cam" {
        2
    } else {
        4
    };
    let duration = if name.starts_with("standing") || name == "monocular" || name == "load-32" {
        14.0
    } else {
        6.0
    };
    let mut s = ScenarioDescription::camera_ring(20261007, count, duration)?;
    // Two opposite ring rays are degenerate at the subject centre; use a 90 degree baseline.
    if count == 2 || (name.starts_with("walking-") && count <= 4) {
        s.cameras = ring(4, 3.0, 1.2, s.skeleton.height_m, Resolution::Hd720)?;
        s.cameras.truncate(count);
    }
    s.motion = if name.starts_with("seated-") {
        Motion::Seated
    } else if name.starts_with("walking")
        || matches!(
            name,
            "bad-calibration" | "unsynchronised" | "mirrored-person" | "lr-swap"
        )
    {
        Motion::WalkInPlace {
            cycle_s: 1.2,
            lift_m: 0.18,
        }
    } else if name.starts_with("turning") {
        Motion::Turn { yaw_rad_s: 0.5 }
    } else if name.starts_with("foot-lift") {
        Motion::FootLift {
            foot: Foot::Left,
            start_s: 2.0,
            rise_s: 0.4,
            hold_s: 1.0,
            lower_s: 0.4,
            height_m: 0.22,
        }
    } else if name.starts_with("jump") {
        Motion::Jump {
            start_s: 2.0,
            duration_s: 0.8,
            height_m: 0.25,
        }
    } else {
        Motion::Stand
    };
    for (i, camera) in s.cameras.iter_mut().enumerate() {
        camera.stream.pixel_noise_std = 1.0;
        camera.stream.clock.offset_s = 0.1 + i as f64 * 0.03;
        camera.stream.clock.drift_ppm = 25.0 + i as f64;
        if name.starts_with("seated-") || name == "occluded-legs" {
            for joint in mocap_core::Joint::ALL
                .iter()
                .filter(|j| j.index() >= mocap_core::Joint::LeftHip.index())
            {
                camera.stream.dropout[joint.index()] = 1.0;
            }
        }
    }
    let effect = match name {
        "bad-calibration" => Some(FaultKind::BadCalibration {
            translation_m: [0.4, 0.1, 0.0],
            rotation_rad: [0.0, 0.15, 0.0],
        }),
        "unsynchronised" => Some(FaultKind::NonSynchronized { offset_s: -0.18 }),
        "mirrored-person" => Some(FaultKind::MirrorPerson),
        "lr-swap" => Some(FaultKind::SwapLeftRight),
        "camera-stall" => Some(FaultKind::CameraStall),
        "reconnect" | "load-32" => Some(FaultKind::Disconnect),
        "clock-reset" => Some(FaultKind::ClockReset),
        "frame-flood" => Some(FaultKind::Flood { multiplier: 100 }),
        "nan-frames" => Some(FaultKind::Invalid {
            values: InvalidValues::Nan,
        }),
        _ => None,
    };
    if let Some(effect) = effect {
        for camera in s
            .cameras
            .iter()
            .take(if name == "camera-stall" { count } else { 1 })
        {
            s.faults.push(Fault {
                camera: camera.key,
                start_s: 2.0,
                end_s: 3.0,
                effect: effect.clone(),
            });
        }
    }
    s.validate()?;
    Ok(s)
}
