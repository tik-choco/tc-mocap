use super::*;
use crate::geometry::{Point, homography, project, quad, subpixel};

fn board() -> BoardSpec {
    BoardSpec {
        squares_x: 7,
        squares_y: 5,
        square_len: 0.04,
        marker_len: 0.03,
        dictionary: Dictionary::Aruco4x4_50,
    }
}

fn rendered(w: usize, h: usize, q: [Point; 4], markers: bool) -> Vec<u8> {
    let b = board();
    let src = [
        Point::new(0., 0.),
        Point::new(7., 0.),
        Point::new(7., 5.),
        Point::new(0., 5.),
    ];
    let inverse = homography(q, src).unwrap();
    let squares = b.marker_squares();
    (0..h)
        .flat_map(|y| (0..w).map(move |x| (x, y)))
        .map(|(x, y)| {
            let mut total = 0;
            for dy in [0.25, 0.75] {
                for dx in [0.25, 0.75] {
                    let p = project(&inverse, Point::new(x as f64 + dx, y as f64 + dy));
                    let value = if p.x < 0. || p.y < 0. || p.x >= 7. || p.y >= 5. {
                        255
                    } else {
                        let (cx, cy) = (p.x as u32, p.y as u32);
                        if (cx + cy) % 2 == 0 {
                            0
                        } else if markers
                            && (0.125..0.875).contains(&(p.x - cx as f64))
                            && (0.125..0.875).contains(&(p.y - cy as f64))
                        {
                            let mx = ((p.x - cx as f64 - 0.125) * 8.) as usize;
                            let my = ((p.y - cy as f64 - 0.125) * 8.) as usize;
                            if mx == 0 || my == 0 || mx == 5 || my == 5 {
                                0
                            } else {
                                let id = squares.iter().position(|&s| s == (cx, cy)).unwrap();
                                if (dictionary::BITS[id] >> (15 - (my - 1) * 4 - (mx - 1))) & 1 == 1
                                {
                                    255
                                } else {
                                    0
                                }
                            }
                        } else {
                            255
                        }
                    };
                    total += value;
                }
            }
            (total / 4) as u8
        })
        .collect()
}

fn blur_noise(pixels: &mut Vec<u8>, w: usize, h: usize) {
    let src = pixels.clone();
    for y in 1..h - 1 {
        for x in 1..w - 1 {
            let mut sum = 0;
            for dy in 0..3 {
                for dx in 0..3 {
                    sum += src[(y + dy - 1) * w + x + dx - 1] as u32;
                }
            }
            pixels[y * w + x] = (sum / 9) as u8;
        }
    }
    let mut rng = 0x12345678u32;
    for p in pixels {
        rng = rng.wrapping_mul(1664525).wrapping_add(1013904223);
        *p = (*p as i32 + (rng % 7) as i32 - 3).clamp(0, 255) as u8;
    }
}

#[test]
fn dictionary_all_ids_rotations_and_correction() {
    for (id, &pattern) in dictionary::BITS.iter().enumerate() {
        let mut bits = pattern;
        for _ in 0..4 {
            assert_eq!(detect::lookup(bits, 0).unwrap().0, id as u32);
            bits = detect::rotate_bits(bits);
        }
        assert_eq!(bits, pattern);
        assert!(detect::lookup(pattern ^ 1, 0).is_none());
        assert_eq!(detect::lookup(pattern ^ 1, 1).unwrap().0, id as u32);
    }
}

#[test]
fn threshold_and_quad_geometry() {
    let mut pixels = vec![240; 80 * 60];
    for y in 15..45 {
        for x in 20..60 {
            pixels[y * 80 + x] = 15;
        }
    }
    let image = GrayImage::new(80, 60, 80, &pixels).unwrap();
    let mask = detect::threshold(image, 13);
    assert_eq!(mask[15 * 80 + 20], 1);
    assert_eq!(mask[5 * 80 + 5], 0);
    assert_eq!(detect::otsu(&pixels), 15);
    let mut points = Vec::new();
    for x in 20..60 {
        points.push(Point::new(x as f64, 15.));
        points.push(Point::new(x as f64, 44.));
    }
    for y in 15..45 {
        points.push(Point::new(20., y as f64));
        points.push(Point::new(59., y as f64));
    }
    assert!(quad(points).is_some());
    assert!(quad(vec![Point::new(0., 0.); 4]).is_none());
}

#[test]
fn homography_and_subpixel() {
    let src = [
        Point::new(0., 0.),
        Point::new(1., 0.),
        Point::new(1., 1.),
        Point::new(0., 1.),
    ];
    let dst = [
        Point::new(30., 40.),
        Point::new(90., 20.),
        Point::new(85., 95.),
        Point::new(15., 80.),
    ];
    let mapping = homography(src, dst).unwrap();
    for i in 0..4 {
        assert!(project(&mapping, src[i]).distance(dst[i]) < 1e-8);
    }
    assert!(homography([Point::default(); 4], dst).is_none());
    let pixels: Vec<u8> = (0..80)
        .flat_map(|y| (0..80).map(move |x| if (x < 40) == (y < 40) { 0 } else { 255 }))
        .collect();
    let image = GrayImage::new(80, 80, 80, &pixels).unwrap();
    let p = subpixel(image, Point::new(40.2, 38.8), 5).unwrap();
    assert!(p.distance(Point::new(39.5, 39.5)) < 0.002);
    assert!(subpixel(image, Point::new(0., 0.), 5).is_none());
}

#[test]
fn synthetic_perspective_rotations_blur_noise_and_occlusion() {
    let base = [
        Point::new(65., 45.),
        Point::new(600., 65.),
        Point::new(565., 435.),
        Point::new(40., 405.),
    ];
    for rotation in 0..4 {
        let q = std::array::from_fn(|i| base[(i + rotation) % 4]);
        let mut pixels = rendered(640, 480, q, true);
        blur_noise(&mut pixels, 640, 480);
        let result = detect(
            GrayImage::new(640, 480, 640, &pixels).unwrap(),
            &board(),
            &DetectorConfig::default(),
        )
        .unwrap();
        assert_eq!(
            result.corners.len(),
            24,
            "rotation {rotation}, stats {:?}",
            result.stats
        );
        let map = homography(
            [
                Point::new(0., 0.),
                Point::new(7., 0.),
                Point::new(7., 5.),
                Point::new(0., 5.),
            ],
            q,
        )
        .unwrap();
        for c in result.corners {
            let p = project(
                &map,
                Point::new((c.id % 6 + 1) as f64, (c.id / 6 + 1) as f64),
            );
            assert!(
                // The renderer samples pixel centres at +0.5 (edge convention); output is pixel-centre.
                p.distance(Point::new(c.u as f64 + 0.5, c.v as f64 + 0.5)) < 0.5,
                "rotation {rotation} id {}",
                c.id
            );
        }
    }
    let mut pixels = rendered(640, 480, base, true);
    for y in 45..140 {
        for x in 140..225 {
            pixels[y * 640 + x] = 255;
        }
    }
    let result = detect(
        GrayImage::new(640, 480, 640, &pixels).unwrap(),
        &board(),
        &DetectorConfig::default(),
    )
    .unwrap();
    assert!(result.corners.len() >= 16 && result.corners.len() < 24);
}

#[test]
fn small_markers_image_edges_and_downscale() {
    for (w, h, q) in [
        (
            320,
            240,
            [
                Point::new(5., 5.),
                Point::new(300., 10.),
                Point::new(290., 230.),
                Point::new(0., 225.),
            ],
        ),
        (
            1280,
            720,
            [
                Point::new(100., 20.),
                Point::new(1120., 50.),
                Point::new(1090., 700.),
                Point::new(90., 660.),
            ],
        ),
    ] {
        let pixels = rendered(w, h, q, true);
        let result = detect(
            GrayImage::new(w, h, w, &pixels).unwrap(),
            &board(),
            &DetectorConfig {
                max_dimension: 640,
                ..Default::default()
            },
        )
        .unwrap();
        assert!(result.corners.len() >= 23, "{w}x{h}: {:?}", result.stats);
    }
}

#[test]
fn negative_images_and_wrong_board() {
    let config = DetectorConfig::default();
    let q = [
        Point::new(40., 40.),
        Point::new(600., 40.),
        Point::new(600., 440.),
        Point::new(40., 440.),
    ];
    let mut noise = vec![0; 640 * 480];
    let mut rng = 25u32;
    for p in &mut noise {
        rng = rng.wrapping_mul(1664525).wrapping_add(1013904223);
        *p = (rng >> 24) as u8;
    }
    for pixels in [vec![255; 640 * 480], noise, rendered(640, 480, q, false)] {
        assert!(
            detect(
                GrayImage::new(640, 480, 640, &pixels).unwrap(),
                &board(),
                &config
            )
            .unwrap()
            .corners
            .is_empty()
        );
    }
    let pixels = rendered(640, 480, q, true);
    for (sx, sy) in [(6, 5), (7, 4), (8, 5), (7, 6)] {
        let wrong = BoardSpec {
            squares_x: sx,
            squares_y: sy,
            ..board()
        };
        let result = detect(
            GrayImage::new(640, 480, 640, &pixels).unwrap(),
            &wrong,
            &config,
        )
        .unwrap();
        // A taller partial board is observationally indistinguishable (see README).
        if (sx, sy) != (7, 6) {
            assert!(result.corners.is_empty(), "wrong {sx}x{sy}");
        }
    }
}

#[test]
fn image_layouts_and_limits() {
    let yuy2 = [10, 99, 20, 88, 30, 99, 40, 88];
    let image = GrayImage::from_yuy2(2, 2, 4, &yuy2).unwrap();
    assert_eq!(image.at(1, 1), 40);
    assert_eq!(
        GrayImage::from_nv12(2, 2, 2, &[1, 2, 3, 4, 128, 128])
            .unwrap()
            .at(1, 1),
        4
    );
    assert!(GrayImage::new(2, 2, usize::MAX, &[0; 8]).is_err());
    assert!(GrayImage::new(9000, 1, 9000, &[]).is_err());
    assert!(GrayImage::from_yuy2(3, 1, 6, &[0; 6]).is_err());
    let rgba = RgbaGray::new(2, 1, 8, &[255, 0, 0, 255, 0, 255, 0, 255]).unwrap();
    assert_eq!(rgba.view().at(0, 0), 77);
    assert_eq!(rgba.view().at(1, 0), 149);
    assert!(RgbaGray::new(1, 1, 4, &[0; 3]).is_err());
    let pixels = vec![255; 80 * 80];
    let result = detect(
        GrayImage::new(80, 80, 80, &pixels).unwrap(),
        &board(),
        &DetectorConfig {
            max_dimension: 0,
            ..Default::default()
        },
    );
    assert_eq!(result.unwrap_err(), Error::InvalidConfig);
    let skinny = vec![255; 8192];
    assert!(
        detect(
            GrayImage::new(8192, 1, 8192, &skinny).unwrap(),
            &board(),
            &DetectorConfig {
                max_dimension: 64,
                ..Default::default()
            }
        )
        .unwrap()
        .corners
        .is_empty()
    );
}

#[test]
fn duplicated_boards_and_work_limit_are_rejected() {
    let left = [
        Point::new(20., 40.),
        Point::new(600., 40.),
        Point::new(600., 440.),
        Point::new(20., 440.),
    ];
    let right = left.map(|p| Point::new(p.x + 640., p.y));
    let a = rendered(1280, 480, left, true);
    let b = rendered(1280, 480, right, true);
    let pixels: Vec<_> = a.iter().zip(b).map(|(&a, b)| a.min(b)).collect();
    let image = GrayImage::new(1280, 480, 1280, &pixels).unwrap();
    let result = detect(
        image,
        &board(),
        &DetectorConfig {
            max_dimension: 1280,
            ..Default::default()
        },
    )
    .unwrap();
    assert!(result.corners.is_empty());
    assert_eq!(result.stats.markers_found, 0);
    let result = detect(
        image,
        &board(),
        &DetectorConfig {
            max_candidates: 1,
            ..Default::default()
        },
    )
    .unwrap();
    assert!(result.stats.work_limit_reached);
    assert!(result.corners.is_empty());
}

#[ignore = "synthetic timing; run in release with --nocapture"]
#[test]
fn timing_720p() {
    let q = [
        Point::new(100., 20.),
        Point::new(1120., 50.),
        Point::new(1090., 700.),
        Point::new(90., 660.),
    ];
    let pixels = rendered(1280, 720, q, true);
    let image = GrayImage::new(1280, 720, 1280, &pixels).unwrap();
    let start = std::time::Instant::now();
    for _ in 0..10 {
        assert_eq!(
            detect(image, &board(), &DetectorConfig::default())
                .unwrap()
                .corners
                .len(),
            24
        );
    }
    eprintln!(
        "synthetic 1280x720: {:.3} ms/detection (10 runs)",
        start.elapsed().as_secs_f64() * 100.
    );
}
