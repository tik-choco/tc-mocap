//! Capture without saving images. Usage: capture_probe [index] [seconds].
use mocap_capture::{CameraSource, LatestFrame};
use mocap_capture_mf::{MfCameraSource, try_list_devices};
use std::time::{Duration, Instant};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args().skip(1);
    let index: u32 = args.next().as_deref().unwrap_or("0").parse()?;
    let seconds: f64 = args.next().as_deref().unwrap_or("5").parse()?;
    if !seconds.is_finite() || !(0.1..=3600.0).contains(&seconds) {
        return Err("seconds must be between 0.1 and 3600".into());
    }
    let device = try_list_devices()?
        .into_iter()
        .find(|d| d.index == index)
        .ok_or("No selected video capture device found")?;
    let mut source = MfCameraSource::open(device)?;
    let mode = source
        .modes()?
        .into_iter()
        .next()
        .ok_or("No supported native media types")?;
    let slot = LatestFrame::new();
    let actual = source.start(mode, slot.clone())?;
    println!(
        "Actual mode: {:?}; controls: {:?}",
        actual.active_mode, actual.controls
    );
    let start = Instant::now();
    let duration = Duration::from_secs_f64(seconds);
    let mut consumed = 0_u64;
    while start.elapsed() < duration {
        let remaining = duration.saturating_sub(start.elapsed());
        if slot
            .wait_take(remaining.min(Duration::from_millis(100)))
            .is_some()
        {
            consumed += 1;
        }
        source.check_health()?;
    }
    let elapsed = start.elapsed().as_secs_f64();
    source.stop();
    let stats = source.stats();
    println!(
        "Captured: {}; consumed: {}; measured fps: {:.3}; drops: {}; mean callback interval ms: {:?}; driver timestamps: {}; arrival timestamps: {}",
        stats.frames,
        consumed,
        stats.frames as f64 / elapsed,
        slot.dropped(),
        stats.mean_callback_interval_ms(),
        stats.driver_timestamp_frames,
        stats.arrival_timestamp_frames
    );
    Ok(())
}
