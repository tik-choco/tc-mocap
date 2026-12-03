//! Print local camera names and supported native modes; never print symbolic links.
use mocap_capture::CameraSource;
use mocap_capture_mf::{MfCameraSource, try_list_devices};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let devices = try_list_devices()?;
    if devices.is_empty() {
        println!("No video capture devices found.");
    }
    for device in devices {
        // Friendly names are local display only. Do not store this output in logs.
        println!("Camera {}: {}", device.index, device.friendly_name);
        let source = MfCameraSource::open(device)?;
        for mode in source.modes()? {
            println!(
                "  {}x{} {:?} {}/{} fps",
                mode.size.width, mode.size.height, mode.format, mode.fps_num, mode.fps_den
            );
        }
    }
    Ok(())
}
