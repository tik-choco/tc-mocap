"""Local OpenCV and Rust boundaries shared by developer tools."""
import argparse
import json
from pathlib import Path
import subprocess

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]


class RustInputRejected(RuntimeError):
    """The built Rust example rejected data, rather than an infrastructure error."""

    def __init__(self, rejection_code="rejected"):
        super().__init__("Rust example rejected input")
        self.rejection_code = rejection_code


def rust_example(name, payload=None, arguments=()):
    """Run a workspace example offline; never echo input or local paths on failure."""
    command = ["cargo", "run", "-q", "--offline", "-p", "mocap-calibration",
               "--target-dir", "target/calibration-tools", "--example", name]
    if arguments:
        command += ["--", *map(str, arguments)]
    result = subprocess.run(command, cwd=ROOT, input=None if payload is None else
                            json.dumps(payload, allow_nan=False), text=True,
                            capture_output=True, timeout=180)
    if result.returncode:
        if any(message in result.stderr for message in
               ("PnP failed:", "Profile validation or serde round-trip failed", "Intrinsics check failed")):
            code = next((label for text, label in
                         [("numerical calibration solver failed", "numerical_failure"),
                          ("degenerate calibration geometry", "degenerate"),
                          ("point is not at positive camera depth", "nonpositive_depth")]
                         if text in result.stderr), "invalid_input")
            raise RustInputRejected(code)
        raise RuntimeError("Rust example could not run or build")
    return json.loads(result.stdout)


def board_arguments(parser):
    parser.add_argument("--squares-x", type=int, default=7)
    parser.add_argument("--squares-y", type=int, default=5)
    parser.add_argument("--square-m", type=float, default=0.04)
    parser.add_argument("--marker-m", type=float, default=0.03)
    parser.add_argument("--dictionary", default="DICT_4X4_50")


def make_board(args):
    if not (args.squares_x >= 3 and args.squares_y >= 3 and
            np.isfinite(args.square_m) and np.isfinite(args.marker_m) and
            0 < args.marker_m < args.square_m):
        raise ValueError("invalid board dimensions")
    if not args.dictionary.startswith("DICT_") or not hasattr(cv2.aruco, args.dictionary):
        raise ValueError("unknown OpenCV dictionary")
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, args.dictionary))
    return cv2.aruco.CharucoBoard((args.squares_x, args.squares_y), args.square_m,
                                 args.marker_m, dictionary)


def intrinsics_json(k, distortion, size, revision=1):
    return {"size": {"width": size[0], "height": size[1]}, "fx": float(k[0, 0]),
            "fy": float(k[1, 1]), "cx": float(k[0, 2]), "cy": float(k[1, 2]),
            "distortion": dict(zip(("k1", "k2", "p1", "p2", "k3"),
                                   map(float, np.asarray(distortion).ravel()[:5]))),
            "revision": revision}


def statistics(residuals):
    values = np.asarray(residuals, dtype=float)
    if not values.size or not np.isfinite(values).all() or (values < 0).any():
        raise ValueError("invalid residual statistics")
    return {"count": int(values.size), "mean_px": float(values.mean()),
            "median_px": float(np.median(values)), "p95_px": float(np.percentile(values, 95)),
            "max_px": float(values.max())}


def project(points, rvec, tvec, k, distortion):
    return cv2.projectPoints(np.asarray(points, dtype=np.float64), rvec, tvec,
                             k, distortion)[0].reshape(-1, 2)


def rotation_difference(a, b):
    delta = a @ b.T
    sine = np.linalg.norm([delta[2, 1] - delta[1, 2], delta[0, 2] - delta[2, 0],
                           delta[1, 0] - delta[0, 1]]) / 2
    cosine = np.clip((np.trace(delta) - 1) / 2, -1., 1.)
    return float(np.arctan2(sine, cosine))


def safe_main(function):
    """Report generic failures without image content, input values, or paths."""
    try:
        function()
    except (ValueError, RuntimeError, OSError, cv2.error, subprocess.SubprocessError,
            KeyError, TypeError, argparse.ArgumentError):
        raise SystemExit("Calibration tool failed; check inputs, quality gates, and local dependencies") from None
