use crate::{BoardSpec, dictionary::BITS};
use std::fmt::Write;

/// Render the default dictionary board at physical millimetre size, with a white margin.
/// Invalid board or margin inputs return an empty string.
pub fn render_board_svg(board: &BoardSpec, margin_mm: f32) -> String {
    if board.validate().is_err() || !margin_mm.is_finite() || margin_mm < 0.0 {
        return String::new();
    }
    // Convert the decimal f32 representation to avoid printing binary rounding noise.
    let decimal = |x: f32| x.to_string().parse::<f64>().unwrap_or(f64::from(x));
    let square = decimal(board.square_len) * 1000.0;
    let marker = decimal(board.marker_len) * 1000.0;
    let margin = decimal(margin_mm);
    let width = square * f64::from(board.squares_x) + margin * 2.0;
    let height = square * f64::from(board.squares_y) + margin * 2.0;
    let mut svg = format!(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{width}mm\" height=\"{height}mm\" viewBox=\"0 0 {width} {height}\"><rect width=\"100%\" height=\"100%\" fill=\"white\"/><g fill=\"black\" shape-rendering=\"crispEdges\">"
    );
    let mut id = 0;
    for y in 0..board.squares_y {
        for x in 0..board.squares_x {
            let left = margin + f64::from(x) * square;
            let top = margin + f64::from(y) * square;
            if (x + y) % 2 == 0 {
                let _ = write!(
                    svg,
                    "<rect x=\"{left}\" y=\"{top}\" width=\"{square}\" height=\"{square}\"/>"
                );
                continue;
            }
            let inset = (square - marker) / 2.0;
            let cell = marker / 6.0;
            for row in 0..6 {
                for col in 0..6 {
                    let white = (1..=4).contains(&row)
                        && (1..=4).contains(&col)
                        && BITS[id] & (1 << (15 - ((row - 1) * 4 + col - 1))) != 0;
                    if !white {
                        let u = left + inset + f64::from(col) * cell;
                        let v = top + inset + f64::from(row) * cell;
                        let _ = write!(
                            svg,
                            "<rect x=\"{u}\" y=\"{v}\" width=\"{cell}\" height=\"{cell}\"/>"
                        );
                    }
                }
            }
            id += 1;
        }
    }
    svg.push_str("</g></svg>");
    svg
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Dictionary;
    #[test]
    fn physical_size_and_dictionary_layout() {
        let b = BoardSpec {
            squares_x: 7,
            squares_y: 5,
            square_len: 0.04,
            marker_len: 0.03,
            dictionary: Dictionary::Aruco4x4_50,
        };
        let svg = render_board_svg(&b, 10.0);
        assert!(svg.contains("width=\"300mm\" height=\"220mm\""));
        assert!(svg.contains("x=\"55\" y=\"15\" width=\"5\""));
        assert!(render_board_svg(&b, f32::NAN).is_empty());
        assert!(render_board_svg(&BoardSpec { squares_x: 50, ..b }, 0.0).is_empty());
    }
    #[test]
    fn svg_rasterization_decodes_all_dictionary_markers_and_corners() {
        let board = BoardSpec {
            squares_x: 7,
            squares_y: 5,
            square_len: 0.04,
            marker_len: 0.03,
            dictionary: Dictionary::Aruco4x4_50,
        };
        let svg = render_board_svg(&board, 10.0);
        let (w, h) = (600, 440);
        let mut pixels = vec![255; w * h];
        // Rasterize the actual vector rectangles at two pixels per millimetre.
        for rect in svg.split("<rect ").skip(1) {
            let attribute = |name: &str| {
                rect.split_once(&format!("{name}=\""))
                    .and_then(|(_, v)| v.split_once('"'))
                    .and_then(|(v, _)| v.parse::<f64>().ok())
            };
            let Some(x) = attribute("x") else { continue };
            let y = attribute("y").unwrap();
            let width = attribute("width").unwrap();
            let height = attribute("height").unwrap();
            for row in (y * 2.0).round() as usize..((y + height) * 2.0).round() as usize {
                for col in (x * 2.0).round() as usize..((x + width) * 2.0).round() as usize {
                    pixels[row * w + col] = 0;
                }
            }
        }
        let image = crate::GrayImage::new(w, h, w, &pixels).unwrap();
        let detected = crate::detect(image, &board, &Default::default()).unwrap();
        assert_eq!(detected.stats.markers_found, 17);
        assert_eq!(detected.corners.len(), 24);
        for corner in detected.corners {
            let u = 20.0 + ((corner.id % 6) + 1) as f32 * 80.0 - 0.5;
            let v = 20.0 + ((corner.id / 6) + 1) as f32 * 80.0 - 0.5;
            assert!((corner.u - u).abs() < 0.2 && (corner.v - v).abs() < 0.2);
        }
    }
}
