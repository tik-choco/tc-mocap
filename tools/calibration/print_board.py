"""Write a local printable ChArUco PNG or SVG at a user-selected destination."""
import argparse
from pathlib import Path

import cv2
import numpy as np

from common import board_arguments, make_board, safe_main


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    board_arguments(parser)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--pixels-per-square", type=int, default=200)
    args = parser.parse_args()
    if args.output.exists() or args.pixels_per_square < 40:
        raise ValueError("use a new output destination and adequate resolution")
    board = make_board(args)
    width, height = args.squares_x * args.pixels_per_square, args.squares_y * args.pixels_per_square
    image = board.generateImage((width, height), marginSize=0, borderBits=1)
    if args.output.suffix.lower() == ".png":
        if not cv2.imwrite(str(args.output), image):
            raise OSError("image write failed")
    elif args.output.suffix.lower() == ".svg":
        # Integer runs preserve marker edges without embedding a raster or using a library.
        runs = []
        for y, row in enumerate(image):
            changes = np.diff(np.r_[False, row == 0, False].astype(int))
            starts, ends = np.flatnonzero(changes == 1), np.flatnonzero(changes == -1)
            runs.extend(f'<rect x="{a}" y="{y}" width="{b-a}" height="1"/>' for a, b in zip(starts, ends))
        physical_w, physical_h = args.squares_x * args.square_m * 1000, args.squares_y * args.square_m * 1000
        args.output.write_text(f'<svg xmlns="http://www.w3.org/2000/svg" width="{physical_w}mm" height="{physical_h}mm" viewBox="0 0 {width} {height}"><title>Print at 100 percent; measure actual square size before calibration</title><rect width="{width}" height="{height}" fill="white"/><g fill="black">' + "".join(runs) + '</g></svg>\n', encoding="utf-8")
    else:
        raise ValueError("output must be PNG or SVG")
    print(f"Board: {args.squares_x * args.square_m * 1000:g} x {args.squares_y * args.square_m * 1000:g} mm; square: {args.square_m * 1000:g} mm")
    print("Print at 100% without fit-to-page. Measure the printed square size and use that measured value for calibration. PNG has no physical print-scale guarantee.")


if __name__ == "__main__":
    safe_main(main)
