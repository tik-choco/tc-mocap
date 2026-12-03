"""Render a known ChArUco camera into a temporary directory and check calibration."""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import tempfile

import cv2
import numpy as np

from charuco_calibrate import BOARD_TO_WORLD
from common import board_arguments, make_board, project, rotation_difference, safe_main


def render_dataset(directory, args):
    """Generate independent synthetic stills and capture metadata (no hardware)."""
    rng = np.random.default_rng(1947)
    board = make_board(args)
    size = (1280, 720)
    k = np.array([[900., 0, 640.], [0, 905., 360.], [0, 0, 1.]])
    render_size = (size[0] * 2, size[1] * 2)
    render_k = k.copy()
    render_k[:2] *= 2
    d = np.array([-.08, .015, .0006, -.0004, -.002]) if args.distortion else np.zeros(5)
    bw, bh = args.squares_x * args.square_m, args.squares_y * args.square_m
    texture = board.generateImage((args.squares_x * 300, args.squares_y * 300), marginSize=0)
    th, tw = texture.shape
    source = np.array([[-.5, -.5], [tw-.5, -.5], [tw-.5, th-.5], [-.5, th-.5]], dtype=np.float32)
    outline = np.array([[0., 0., 0.], [bw, 0., 0.], [bw, bh, 0.], [0., bh, 0.]])
    u, v = np.meshgrid(np.arange(render_size[0]), np.arange(render_size[1]))
    target = np.column_stack((u.ravel(), v.ravel())).astype(float)
    ideal = cv2.undistortPointsIter(target.reshape(-1, 1, 2), render_k, d, None, render_k,
                                   (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 50, 1e-12)).reshape(render_size[1], render_size[0], 2)
    mapping_x, mapping_y = ideal[:, :, 0].astype(np.float32), ideal[:, :, 1].astype(np.float32)
    views, worlds, truth = {}, [], {}
    for index in range(args.views + 4):
        world = index >= args.views
        if world:
            rv, distance, cx, cy = np.array([.2, -.3, .04]), .9, 640., 360.
        else:
            rv = rng.uniform([-.6, -.65, -.25], [.6, .65, .25])
            distance = rng.uniform(.65, 1.3)
            cx, cy = rng.uniform([270., 190.], [1010., 530.])
        r = cv2.Rodrigues(rv)[0]
        center = np.array([(cx - k[0, 2]) * distance / k[0, 0],
                           (cy - k[1, 2]) * distance / k[1, 1], distance])
        tv = center - r @ np.array([bw/2, bh/2, 0.])
        destination = project(outline, rv, tv, render_k, np.zeros(5)).astype(np.float32)
        h = cv2.getPerspectiveTransform(source, destination)
        image = cv2.warpPerspective(texture, h, render_size, flags=cv2.INTER_LINEAR,
                                    borderMode=cv2.BORDER_CONSTANT, borderValue=245)
        if args.distortion:
            image = cv2.remap(image, mapping_x, mapping_y, cv2.INTER_LINEAR,
                              borderMode=cv2.BORDER_CONSTANT, borderValue=245)
        image = cv2.resize(image, size, interpolation=cv2.INTER_AREA)
        image = cv2.GaussianBlur(image, (3, 3), .5)
        # Independent read noise makes repeated world views distinct sensor-like samples.
        image = np.clip(image.astype(float) + rng.normal(0, .5, image.shape), 0, 255).astype(np.uint8)
        name = f"world{index - args.views}.png" if world else f"view{index:03}.png"
        if not cv2.imwrite(str(directory / name), image):
            raise OSError("synthetic image write failed")
        views[name] = float(index)
        if world:
            worlds.append(name)
            truth = {"rotation": r @ BOARD_TO_WORLD, "translation": tv}
    configuration = {"camera": {"device": 0, "index": 0}, "lens_id": "synthetic-lens",
                     "resolution": {"width": size[0], "height": size[1]},
                     "crop": {"x": 0, "y": 0, "width": size[0], "height": size[1]},
                     "focus": {"Locked": {"setting_id": "synthetic-fixed"}}}
    (directory / "observations.json").write_text(json.dumps(views), encoding="utf-8")
    (directory / "configuration.json").write_text(json.dumps(configuration), encoding="utf-8")
    return k, d, truth, worlds


def exercise(directory, args):
    k, d, truth, worlds = render_dataset(directory, args)
    command = [sys.executable, str(Path(__file__).with_name("charuco_calibrate.py")),
               "--images", str(directory), "--observations", str(directory / "observations.json"),
               "--configuration", str(directory / "configuration.json"),
               "--output", str(directory / "profile.json"), "--report", str(directory / "report.json"),
               "--squares-x", str(args.squares_x), "--squares-y", str(args.squares_y),
               "--square-m", str(args.square_m), "--marker-m", str(args.marker_m),
               "--dictionary", args.dictionary, "--world-view", *worlds]
    result = subprocess.run(command, capture_output=True, text=True, timeout=240)
    if result.returncode:
        # Only aggregate report, never raw detector errors or image data.
        report = directory / "report.json"
        if report.exists():
            print(report.read_text(encoding="utf-8"))
        raise RuntimeError("synthetic end-to-end calibration failed")
    profile = json.loads((directory / "profile.json").read_text(encoding="utf-8"))
    report = json.loads((directory / "report.json").read_text(encoding="utf-8"))
    intr = profile["intrinsics"]
    focal_relative = max(abs(intr["fx"] / k[0, 0] - 1), abs(intr["fy"] / k[1, 1] - 1))
    principal_error = np.linalg.norm([intr["cx"] - k[0, 2], intr["cy"] - k[1, 2]])
    q = np.array(profile["extrinsics"]["rotation"])
    # nalgebra Quaternion serde order is x,y,z,w.
    angle = 2 * np.arctan2(np.linalg.norm(q[:3]), q[3])
    estimated_r = cv2.Rodrigues(q[:3] / max(np.linalg.norm(q[:3]), 1e-15) * angle)[0]
    estimated_t = np.array(profile["extrinsics"]["translation"])
    rotation_error = rotation_difference(estimated_r, truth["rotation"])
    center_error = np.linalg.norm(-estimated_r.T @ estimated_t + truth["rotation"].T @ truth["translation"])
    estimated_k = np.array([[intr["fx"], 0, intr["cx"]], [0, intr["fy"], intr["cy"]], [0, 0, 1.]])
    estimated_d = np.array([intr["distortion"][n] for n in ["k1", "k2", "p1", "p2", "k3"]])
    x, y = np.meshgrid(np.linspace(-.55, .55, 21), np.linspace(-.3, .3, 15))
    rays = np.column_stack([x.ravel(), y.ravel(), np.ones(x.size)])
    projection_error = float(np.max(np.linalg.norm(project(rays, np.zeros(3), np.zeros(3), estimated_k, estimated_d) -
                                                   project(rays, np.zeros(3), np.zeros(3), k, d), axis=1)))
    summary = {"synthetic_only": True, "distortion_enabled": args.distortion, "views": args.views + 4,
               "focal_relative_error_max": float(focal_relative), "principal_point_error_px": float(principal_error),
               "world_rotation_error_rad": rotation_error, "world_center_error_m": float(center_error),
               "camera_projection_truth_max_px": projection_error,
               "validation_reprojection": report["validation_reprojection"],
               "fit_coverage": report["fit_coverage"], "validation_coverage": report["validation_coverage"],
               "angle_spread_degrees": report["angle_spread_degrees"], "depth_range_m": report["depth_range_m"],
               "passed": report["passed"]}
    # Truth tolerances account for raster interpolation and corner localization;
    # they are separate from the held-out 2/5 px admission gates.
    if not (focal_relative < .015 and principal_error < 5 and rotation_error < .015 and
            center_error < .015 and projection_error < 5):
        print(json.dumps(summary, indent=2))
        raise RuntimeError("synthetic calibration differs from ground truth")
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    board_arguments(parser)
    parser.add_argument("--views", type=int, default=72)
    parser.add_argument("--distortion", action="store_true")
    parser.add_argument("--output-dir", type=Path, help="explicit opt-in to KEEP generated synthetic images")
    parser.add_argument("--summary", type=Path, help="explicit destination for aggregate ground-truth comparison")
    args = parser.parse_args()
    if args.views < 36:
        raise ValueError("at least 36 moving views required for this synthetic test")
    if args.output_dir:
        args.output_dir.mkdir(parents=True, exist_ok=False)
        summary = exercise(args.output_dir, args)
    else:
        with tempfile.TemporaryDirectory(prefix="charuco-synthetic-") as directory:
            summary = exercise(Path(directory), args)
    if args.summary:
        args.summary.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    safe_main(main)
