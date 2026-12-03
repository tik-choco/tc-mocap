use crate::geometry::{Point, homography, project, quad, subpixel};
use crate::{BoardSpec, Corner, Detection, DetectorConfig, GrayImage};

const UNIT: [Point; 4] = [
    Point { x: 0., y: 0. },
    Point { x: 1., y: 0. },
    Point { x: 1., y: 1. },
    Point { x: 0., y: 1. },
];

#[derive(Clone)]
struct Marker {
    id: u32,
    corners: [Point; 4],
}

pub(crate) fn otsu(pixels: &[u8]) -> u8 {
    let mut histogram = [0usize; 256];
    for &p in pixels {
        histogram[p as usize] += 1;
    }
    let total_sum: f64 = histogram
        .iter()
        .enumerate()
        .map(|(i, &n)| i as f64 * n as f64)
        .sum();
    let (mut count, mut sum, mut best, mut threshold) = (0usize, 0., -1., 0);
    for (i, &n) in histogram.iter().enumerate() {
        count += n;
        sum += i as f64 * n as f64;
        if count == 0 || count == pixels.len() {
            continue;
        }
        let diff = sum / count as f64 - (total_sum - sum) / (pixels.len() - count) as f64;
        let score = count as f64 * (pixels.len() - count) as f64 * diff * diff;
        if score > best {
            best = score;
            threshold = i as u8;
        }
    }
    threshold
}

pub(crate) fn threshold(image: GrayImage<'_>, window: usize) -> Vec<u8> {
    let (w, h) = (image.width, image.height);
    let mut integral = vec![0u64; (w + 1) * (h + 1)];
    for y in 0..h {
        let mut sum = 0;
        for x in 0..w {
            sum += image.at(x, y) as u64;
            integral[(y + 1) * (w + 1) + x + 1] = integral[y * (w + 1) + x + 1] + sum;
        }
    }
    let mut output = vec![0; w * h];
    let r = window / 2;
    for y in 0..h {
        for x in 0..w {
            let (x0, y0, x1, y1) = (
                x.saturating_sub(r),
                y.saturating_sub(r),
                (x + r + 1).min(w),
                (y + r + 1).min(h),
            );
            let sum = integral[y1 * (w + 1) + x1] + integral[y0 * (w + 1) + x0]
                - integral[y0 * (w + 1) + x1]
                - integral[y1 * (w + 1) + x0];
            output[y * w + x] = u8::from(
                (image.at(x, y) as f64) < sum as f64 / ((x1 - x0) * (y1 - y0)) as f64 - 7.,
            );
        }
    }
    output
}

/// Trace dark connected borders; convex hulls discard interior code boundaries.
fn candidates(mut binary: Vec<u8>, w: usize, h: usize, limit: usize) -> (Vec<[Point; 4]>, bool) {
    let mut output = Vec::new();
    let mut queue = Vec::new();
    let mut components = 0;
    for start in 0..binary.len() {
        if binary[start] != 1 {
            continue;
        }
        components += 1;
        if components > 32768 {
            return (output, true);
        }
        queue.clear();
        queue.push(start);
        binary[start] = 2;
        let mut head = 0;
        let mut border = Vec::new();
        let mut touches_edge = false;
        while head < queue.len() {
            let i = queue[head];
            head += 1;
            let (x, y) = (i % w, i / w);
            let mut on_border = false;
            touches_edge |= x == 0 || y == 0 || x + 1 == w || y + 1 == h;
            for (nx, ny) in [
                (x.wrapping_sub(1), y),
                (x + 1, y),
                (x, y.wrapping_sub(1)),
                (x, y + 1),
            ] {
                if nx >= w || ny >= h {
                    on_border = true;
                    continue;
                }
                let j = ny * w + nx;
                match binary[j] {
                    1 => {
                        binary[j] = 2;
                        queue.push(j);
                    }
                    0 => on_border = true,
                    _ => {}
                }
            }
            binary[i] = 2;
            if on_border {
                border.push(Point::new(x as f64, y as f64));
            }
        }
        // Mark processed cells separately so following components cannot rejoin them.
        if touches_edge || queue.len() < 24 || queue.len() > w * h / 3 {
            continue;
        }
        if let Some(q) = quad(border) {
            output.push(q);
            if output.len() >= limit {
                return (output, true);
            }
        }
    }
    (output, false)
}

pub(crate) fn rotate_bits(bits: u16) -> u16 {
    let mut out = 0;
    for y in 0..4 {
        for x in 0..4 {
            let bit = (bits >> (15 - (3 - x) * 4 - y)) & 1;
            out = (out << 1) | bit;
        }
    }
    out
}

pub(crate) fn lookup(mut bits: u16, max_hamming: u32) -> Option<(u32, usize)> {
    let mut matches = Vec::new();
    for rotation in 0..4 {
        for (id, &pattern) in crate::dictionary::BITS.iter().enumerate() {
            let distance = (bits ^ pattern).count_ones();
            if distance <= max_hamming {
                matches.push((distance, id as u32, rotation));
            }
        }
        bits = rotate_bits(bits);
    }
    matches.sort_unstable();
    let best = *matches.first()?;
    if matches.get(1).is_some_and(|other| other.0 == best.0) {
        return None;
    }
    Some((best.1, best.2))
}

fn decode(image: GrayImage<'_>, q: [Point; 4], max_hamming: u32) -> Option<Marker> {
    let h = homography(UNIT, q)?;
    let mut pixels = Vec::with_capacity(36 * 16);
    let mut cells = [0.; 36];
    // Four-by-four samples from the central 60% of each unwarped cell.
    for y in 0..6 {
        for x in 0..6 {
            let mut sum = 0.;
            for sy in 0..4 {
                for sx in 0..4 {
                    let p = project(
                        &h,
                        Point::new(
                            (x as f64 + 0.2 + sx as f64 * 0.2) / 6.,
                            (y as f64 + 0.2 + sy as f64 * 0.2) / 6.,
                        ),
                    );
                    let value = image.sample(p.x, p.y);
                    pixels.push(value.round() as u8);
                    sum += value;
                }
            }
            cells[y * 6 + x] = sum / 16.;
        }
    }
    let minimum = *pixels.iter().min()? as f64;
    let maximum = *pixels.iter().max()? as f64;
    if maximum - minimum < 40. {
        return None;
    }
    let threshold = otsu(&pixels) as f64;
    let mut border_errors = 0;
    let mut bits = 0;
    for y in 0..6 {
        for x in 0..6 {
            let white = cells[y * 6 + x] > threshold;
            if x == 0 || y == 0 || x == 5 || y == 5 {
                border_errors += usize::from(white);
            } else {
                bits = (bits << 1) | u16::from(white);
            }
        }
    }
    if border_errors > 1 {
        return None;
    }
    let (id, rotation) = lookup(bits, max_hamming)?;
    // rotate_bits is clockwise; canonical top-left is the corresponding old corner.
    let corners = std::array::from_fn(|i| q[(i + 4 - rotation) % 4]);
    Some(Marker { id, corners })
}

pub(crate) fn detect(
    image: GrayImage<'_>,
    board: &BoardSpec,
    config: &DetectorConfig,
) -> Detection {
    let scale = (image.width.max(image.height) as f64 / config.max_dimension as f64).max(1.);
    let (w, h) = (
        ((image.width as f64 / scale).round() as usize).max(1),
        ((image.height as f64 / scale).round() as usize).max(1),
    );
    let (sx, sy) = (
        image.width as f64 / w as f64,
        image.height as f64 / h as f64,
    );
    let pixels: Vec<u8> = (0..h)
        .flat_map(|y| {
            (0..w).map(move |x| {
                image
                    .sample((x as f64 + 0.5) * sx - 0.5, (y as f64 + 0.5) * sy - 0.5)
                    .round() as u8
            })
        })
        .collect();
    let small = GrayImage::new(w, h, w, &pixels).expect("bounded detector image");
    let mut result = Detection::default();
    let mut markers: Vec<Marker> = Vec::new();
    let mut ambiguous = Vec::new();
    for window in [3, 13, 23, 43] {
        let remaining = config
            .max_candidates
            .saturating_sub(result.stats.candidates_examined);
        if remaining == 0 {
            result.stats.work_limit_reached = true;
            return result;
        }
        let (quads, capped) = candidates(threshold(small, window), w, h, remaining);
        result.stats.candidates_examined += quads.len();
        if capped {
            result.stats.work_limit_reached = true;
            return result;
        }
        for q in quads {
            let Some(mut marker) = decode(small, q, config.max_hamming) else {
                continue;
            };
            for corner in &mut marker.corners {
                *corner = Point::new((corner.x + 0.5) * sx - 0.5, (corner.y + 0.5) * sy - 0.5);
                if let Some(refined) = subpixel(image, *corner, 3) {
                    *corner = refined;
                }
            }
            if let Some(existing) = markers.iter_mut().find(|m| m.id == marker.id) {
                let distance = existing
                    .corners
                    .iter()
                    .zip(marker.corners)
                    .map(|(&a, b)| a.distance(b))
                    .sum::<f64>()
                    / 4.;
                if distance > 5. {
                    ambiguous.push(marker.id);
                }
            } else {
                markers.push(marker);
            }
        }
    }
    markers.retain(|m| !ambiguous.contains(&m.id));
    markers.sort_by_key(|m| m.id);
    result.stats.marker_ids = markers.iter().map(|m| m.id).collect();
    result.stats.markers_found = markers.len();
    let squares = board.marker_squares();
    if markers.iter().any(|m| m.id as usize >= squares.len()) {
        return result;
    }
    let margin = (1. - board.marker_len as f64 / board.square_len as f64) / 2.;
    let mut mappings = Vec::new();
    for m in &markers {
        let (x, y) = squares[m.id as usize];
        let (x, y) = (x as f64, y as f64);
        let src = [
            Point::new(x + margin, y + margin),
            Point::new(x + 1. - margin, y + margin),
            Point::new(x + 1. - margin, y + 1. - margin),
            Point::new(x + margin, y + 1. - margin),
        ];
        if let Some(h) = homography(src, m.corners) {
            mappings.push((m, x as u32, y as u32, h));
        }
    }
    for y in 1..board.squares_y {
        for x in 1..board.squares_x {
            let adjacent: Vec<_> = mappings
                .iter()
                .filter(|(_, mx, my, _)| (*mx == x || *mx + 1 == x) && (*my == y || *my + 1 == y))
                .collect();
            if adjacent.len() < 2 {
                continue;
            }
            let estimates: Vec<_> = adjacent
                .iter()
                .map(|(_, _, _, h)| project(h, Point::new(x as f64, y as f64)))
                .collect();
            let p = Point::new(
                estimates.iter().map(|p| p.x).sum::<f64>() / estimates.len() as f64,
                estimates.iter().map(|p| p.y).sum::<f64>() / estimates.len() as f64,
            );
            let edge = adjacent
                .iter()
                .map(|(m, _, _, _)| m.corners[0].distance(m.corners[1]))
                .fold(f64::INFINITY, f64::min);
            if estimates
                .iter()
                .any(|e| e.distance(p) > 3f64.max(edge * 0.12))
            {
                // Reject incompatible ID geometry, including a wrong board width.
                result.corners.clear();
                return result;
            }
            let nearest = adjacent
                .iter()
                .flat_map(|(m, _, _, _)| m.corners)
                .map(|c| c.distance(p))
                .fold(f64::INFINITY, f64::min);
            let window = ((nearest - 2.).floor() as usize).clamp(2, 10);
            if let Some(refined) = subpixel(image, p, window) {
                result.corners.push(Corner {
                    id: (y - 1) * (board.squares_x - 1) + x - 1,
                    // Raw pixel-centre convention (OpenCV 4.12 CharucoDetector adds +0.5 here).
                    u: refined.x as f32,
                    v: refined.y as f32,
                });
            }
        }
    }
    result
}
