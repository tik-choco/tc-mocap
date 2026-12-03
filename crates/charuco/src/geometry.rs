use crate::GrayImage;

#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Point {
    pub x: f64,
    pub y: f64,
}
impl Point {
    pub fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }
    pub fn distance(self, b: Self) -> f64 {
        (self.x - b.x).hypot(self.y - b.y)
    }
}
fn cross(a: Point, b: Point, c: Point) -> f64 {
    (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)
}

/// Convex hull followed by perimeter-relative polygon simplification.
pub(crate) fn quad(mut points: Vec<Point>) -> Option<[Point; 4]> {
    points.sort_unstable_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
    points.dedup_by(|a, b| a.x == b.x && a.y == b.y);
    if points.len() < 4 {
        return None;
    }
    let mut hull = Vec::new();
    for &p in &points {
        while hull.len() >= 2 && cross(hull[hull.len() - 2], hull[hull.len() - 1], p) <= 0. {
            hull.pop();
        }
        hull.push(p);
    }
    let lower = hull.len();
    for &p in points.iter().rev().skip(1) {
        while hull.len() > lower && cross(hull[hull.len() - 2], hull[hull.len() - 1], p) <= 0. {
            hull.pop();
        }
        hull.push(p);
    }
    hull.pop();
    let perimeter: f64 = (0..hull.len())
        .map(|i| hull[i].distance(hull[(i + 1) % hull.len()]))
        .sum();
    if perimeter < 32. {
        return None;
    }
    let epsilon = perimeter * 0.025;
    while hull.len() > 4 {
        let (index, distance) = (0..hull.len())
            .map(|i| {
                let a = hull[(i + hull.len() - 1) % hull.len()];
                let c = hull[(i + 1) % hull.len()];
                (i, cross(a, hull[i], c).abs() / a.distance(c))
            })
            .min_by(|a, b| a.1.total_cmp(&b.1))?;
        if distance > epsilon {
            return None;
        }
        hull.remove(index);
    }
    if hull.len() != 4 {
        return None;
    }
    let q: [Point; 4] = hull.try_into().ok()?;
    if (0..4).any(|i| {
        q[i].distance(q[(i + 1) % 4]) < 6. || cross(q[i], q[(i + 1) % 4], q[(i + 2) % 4]) < 8.
    }) {
        return None;
    }
    Some(q)
}

/// Four-point projective mapping, solved with pivoted elimination.
pub(crate) fn homography(src: [Point; 4], dst: [Point; 4]) -> Option<[f64; 8]> {
    let mut a = [[0.; 9]; 8];
    for i in 0..4 {
        let (x, y, u, v) = (src[i].x, src[i].y, dst[i].x, dst[i].y);
        a[2 * i] = [x, y, 1., 0., 0., 0., -u * x, -u * y, u];
        a[2 * i + 1] = [0., 0., 0., x, y, 1., -v * x, -v * y, v];
    }
    for c in 0..8 {
        let r = (c..8).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs()))?;
        a.swap(c, r);
        if a[c][c].abs() < 1e-12 {
            return None;
        }
        let divisor = a[c][c];
        for value in &mut a[c][c..] {
            *value /= divisor;
        }
        let pivot = a[c];
        for (r, row) in a.iter_mut().enumerate() {
            if r != c {
                let factor = row[c];
                for (value, p) in row[c..].iter_mut().zip(&pivot[c..]) {
                    *value -= factor * p;
                }
            }
        }
    }
    Some(std::array::from_fn(|i| a[i][8]))
}
pub(crate) fn project(h: &[f64; 8], p: Point) -> Point {
    let z = h[6] * p.x + h[7] * p.y + 1.;
    Point::new(
        (h[0] * p.x + h[1] * p.y + h[2]) / z,
        (h[3] * p.x + h[4] * p.y + h[5]) / z,
    )
}

/// Gaussian-weighted gradient orthogonality iteration (cornerSubPix family).
pub(crate) fn subpixel(image: GrayImage<'_>, initial: Point, window: usize) -> Option<Point> {
    let mut p = initial;
    let w = window as i32;
    if w < 1 {
        return None;
    }
    for _ in 0..40 {
        if p.x < w as f64 + 1.
            || p.y < w as f64 + 1.
            || p.x >= (image.width as i32 - w - 2) as f64
            || p.y >= (image.height as i32 - w - 2) as f64
        {
            return None;
        }
        let (mut a, mut b, mut c, mut rx, mut ry) = (0., 0., 0., 0., 0.);
        for y in -w..=w {
            for x in -w..=w {
                let (xx, yy) = (p.x + x as f64, p.y + y as f64);
                let gx = image.sample(xx + 1., yy) - image.sample(xx - 1., yy);
                let gy = image.sample(xx, yy + 1.) - image.sample(xx, yy - 1.);
                let weight = (-(x * x + y * y) as f64 / (w * w) as f64).exp();
                let (aa, bb, cc) = (weight * gx * gx, weight * gx * gy, weight * gy * gy);
                a += aa;
                b += bb;
                c += cc;
                rx += aa * x as f64 + bb * y as f64;
                ry += bb * x as f64 + cc * y as f64;
            }
        }
        let det = a * c - b * b;
        if det <= 1e-9 || !det.is_finite() {
            return None;
        }
        let next = Point::new(p.x + (c * rx - b * ry) / det, p.y + (a * ry - b * rx) / det);
        if !next.x.is_finite() || !next.y.is_finite() || next.distance(initial) > window as f64 {
            return None;
        }
        let delta = p.distance(next);
        p = next;
        if delta < 0.001 {
            break;
        }
    }
    Some(p)
}
