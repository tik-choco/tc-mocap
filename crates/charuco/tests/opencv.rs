use mocap_charuco::{BoardSpec, DetectorConfig, Dictionary, GrayImage, detect};

#[test]
fn opencv_412_cross_check() {
    for name in ["front", "perspective", "noise", "edge"] {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures");
        let pgm = std::fs::read(dir.join(format!("{name}.pgm"))).unwrap();
        assert!(pgm.starts_with(b"P5\n640 480\n255\n"));
        let json = std::fs::read_to_string(dir.join(format!("{name}.json"))).unwrap();
        let corners = json
            .split("\"corners\":")
            .nth(1)
            .unwrap()
            .split("\"marker_ids\"")
            .next()
            .unwrap();
        let numbers: Vec<f64> = corners
            .split(|c: char| c.is_whitespace() || "[],:".contains(c))
            .filter_map(|s| s.parse().ok())
            .collect();
        let expected: Vec<_> = numbers
            .chunks_exact(3)
            .map(|c| (c[0] as u32, c[1], c[2]))
            .collect();
        let board = BoardSpec {
            squares_x: 7,
            squares_y: 5,
            square_len: 0.04,
            marker_len: 0.03,
            dictionary: Dictionary::Aruco4x4_50,
        };
        let result = detect(
            GrayImage::new(640, 480, 640, &pgm[15..]).unwrap(),
            &board,
            &DetectorConfig::default(),
        )
        .unwrap();
        let missing: Vec<_> = expected
            .iter()
            .filter(|&&(id, _, _)| !result.corners.iter().any(|c| c.id == id))
            .collect();
        assert!(
            missing.len() <= 1,
            "{name}: missing {missing:?}; stats {:?}; got {:?}",
            result.stats,
            result.corners
        );
        assert!(
            missing
                .iter()
                .all(|&&(id, _, _)| id % 6 == 0 || id % 6 == 5 || id / 6 == 0 || id / 6 == 3)
        );
        let mut errors = Vec::new();
        for c in result.corners {
            let &(_, u, v) = expected
                .iter()
                .find(|&&(id, _, _)| id == c.id)
                .unwrap_or_else(|| panic!("{name}: extra id {}", c.id));
            // OpenCV 4.12 CharucoDetector reports pixel-centre + 0.5; this crate does not.
            errors.push((c.u as f64 + 0.5 - u).hypot(c.v as f64 + 0.5 - v));
        }
        errors.sort_by(f64::total_cmp);
        let median = errors[errors.len() / 2];
        let maximum = *errors.last().unwrap();
        eprintln!(
            "{name}: matched={}, missing={}, median={median:.6} px, max={maximum:.6} px",
            errors.len(),
            missing.len()
        );
        assert!(median <= 0.15, "{name} median {median}");
        assert!(maximum <= 0.5, "{name} maximum {maximum}");
    }
}
