//! Repair isolated label reversals before temporal interpolation mixes limbs.
use super::*;

pub(super) fn correct_swaps(camera: &Camera) -> Camera {
    let mut result = camera.clone();
    for i in 1..camera.frames.len().saturating_sub(1) {
        let (a, b, c) = (
            &camera.frames[i - 1],
            &camera.frames[i],
            &camera.frames[i + 1],
        );
        if b.time - a.time > GAP || c.time - b.time > GAP {
            continue;
        }
        let whole_body_swap = [a, c].iter().all(|neighbor| {
            let costs: Vec<_> = Joint::ALL
                .iter()
                .filter_map(|j| {
                    let (l, r) = (j.index(), j.mirrored().index());
                    if l >= r {
                        return None;
                    }
                    let (left, right) = (b.pixels[l]?, b.pixels[r]?);
                    let (nl, nr) = (neighbor.pixels[l]?, neighbor.pixels[r]?);
                    Some((
                        (left - nl).norm_squared() + (right - nr).norm_squared(),
                        (left - nr).norm_squared() + (right - nl).norm_squared(),
                    ))
                })
                .collect();
            let direct: f64 = costs.iter().map(|c| c.0).sum();
            let swapped: f64 = costs.iter().map(|c| c.1).sum();
            costs.len() >= 4
                && swapped < direct * 0.25
                && costs.iter().filter(|(d, s)| s < &(d * 0.25)).count() * 4 >= costs.len() * 3
                && (direct - swapped) * (720.0 / camera.size.height as f64).powi(2)
                    > 72.0 * costs.len() as f64
        });
        for joint in Joint::ALL {
            let (l, r) = (joint.index(), joint.mirrored().index());
            if l >= r {
                continue;
            }
            // Both temporal neighbours must independently support the reversal.
            // Missing detections stay missing; no predicted coordinates enter fit.
            let cost = |neighbor: &Frame| -> Option<(f64, f64)> {
                let (left, right) = (b.pixels[l]?, b.pixels[r]?);
                let (nl, nr) = (neighbor.pixels[l]?, neighbor.pixels[r]?);
                let scale = 720.0 / camera.size.height as f64;
                Some((
                    ((left - nl).norm_squared() + (right - nr).norm_squared()) * scale * scale,
                    ((left - nr).norm_squared() + (right - nl).norm_squared()) * scale * scale,
                ))
            };
            if whole_body_swap
                || [a, c].iter().all(|n| {
                    cost(n).is_some_and(|(direct, swapped)| {
                        swapped < direct * 0.25 && direct - swapped > 72.0
                    })
                })
            {
                result.frames[i].pixels.swap(l, r);
            }
        }
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn isolated_swap_is_corrected_before_interpolation_without_filling_missing_points() {
        let mut camera = Camera {
            id: CameraKey {
                device: mocap_core::DeviceId::LOCAL,
                index: 0,
            },
            size: ImageSize {
                width: 1280,
                height: 720,
            },
            known: None,
            frames: (0..5)
                .map(|i| {
                    let mut pixels = [None; JOINTS];
                    pixels[9] = Some(Vector2::new(300.0 + i as f64, 400.0));
                    pixels[10] = Some(Vector2::new(600.0 + i as f64, 400.0));
                    Frame {
                        time: 1.0 + i as f64 * 0.03,
                        pixels,
                    }
                })
                .collect(),
        };
        let original = camera.clone();
        camera.frames[2].pixels.swap(9, 10);
        let clean = correct_swaps(&camera);
        assert_eq!(clean.frames[2].pixels, original.frames[2].pixels);
        assert_eq!(interpolate(&clean, 1.045), interpolate(&original, 1.045));
        camera.frames[2].pixels[9] = None;
        let missing = correct_swaps(&camera);
        assert!(missing.frames[2].pixels[9].is_none());
        camera.frames[2].time += 0.2;
        assert_eq!(
            correct_swaps(&camera).frames[2].pixels,
            camera.frames[2].pixels
        );
    }

    #[test]
    fn persistent_reversal_or_smooth_crossing_is_not_relabelled() {
        let mut camera = Camera {
            id: CameraKey {
                device: mocap_core::DeviceId::LOCAL,
                index: 0,
            },
            size: ImageSize {
                width: 1280,
                height: 720,
            },
            known: None,
            frames: (0..5)
                .map(|i| {
                    let mut pixels = [None; JOINTS];
                    pixels[9] = Some(Vector2::new(300.0 + i as f64 * 40.0, 400.0));
                    pixels[10] = Some(Vector2::new(460.0 - i as f64 * 40.0, 400.0));
                    Frame {
                        time: 1.0 + i as f64 * 0.03,
                        pixels,
                    }
                })
                .collect(),
        };
        for _ in 0..2 {
            let clean = correct_swaps(&camera);
            for (a, b) in camera.frames.iter().zip(&clean.frames) {
                assert_eq!(a.pixels, b.pixels);
            }
            for frame in &mut camera.frames {
                frame.pixels.swap(9, 10);
            }
        }
    }
}
