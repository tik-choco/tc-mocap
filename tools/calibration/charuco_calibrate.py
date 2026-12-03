"""Calibrate deliberately captured local stills, holding out independent views."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import tempfile

import cv2
import numpy as np

from common import (board_arguments, intrinsics_json, make_board, project,
                    rotation_difference, rust_example, safe_main, statistics)

# Board +X right, +Y down, +Z forward -> internal +X right, +Y up, +Z back.
BOARD_TO_WORLD = np.diag([1., -1., -1.])


def detect_views(directory, board, observations):
    detector = cv2.aruco.CharucoDetector(board)
    views, hashes, size = [], set(), None
    for name, time_s in sorted(observations.items(), key=lambda entry: entry[1]):
        # Only immediate directory members; metadata must not escape the input directory.
        if Path(name).name != name or not isinstance(time_s, (int, float)) or not np.isfinite(time_s):
            raise ValueError("invalid observation manifest")
        path = directory / name
        digest = hashlib.sha256(path.read_bytes()).digest()
        if digest in hashes:
            raise ValueError("duplicate image is not independent evidence")
        hashes.add(digest)
        image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if image is None:
            raise ValueError("unreadable image")
        current = (image.shape[1], image.shape[0])
        if size is not None and current != size:
            raise ValueError("mixed image configurations")
        size = current
        corners, ids, _, _ = detector.detectBoard(image)
        if ids is None or len(ids) < 8:
            raise ValueError("each supplied view needs at least eight detected corners")
        points, pixels = board.matchImagePoints(corners, ids)
        views.append({"name": name, "time_s": float(time_s),
                      "points": points.reshape(-1, 3), "pixels": pixels.reshape(-1, 2)})
    if len({v["time_s"] for v in views}) != len(views):
        raise ValueError("capture times must be unique")
    return views, size


def fit_intrinsics(views, size):
    rms, k, d, _, _ = cv2.calibrateCamera(
        [v["points"] for v in views], [v["pixels"] for v in views], size, None, None,
        flags=cv2.CALIB_USE_LU,
        criteria=(cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 100, 1e-10))
    if not np.isfinite(rms) or not np.isfinite(k).all() or not np.isfinite(d).all():
        raise ValueError("nonfinite calibration")
    return k, d


def pose(view, k, d):
    ok, rv, tv = cv2.solvePnP(view["points"], view["pixels"], k, d,
                            flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise ValueError("pose estimation failed")
    r = cv2.Rodrigues(rv)[0]
    depths = (view["points"] @ r.T + tv.ravel())[:, 2]
    if not np.isfinite(depths).all() or (depths <= 0).any():
        raise ValueError("nonpositive depth")
    return r, tv.ravel(), np.linalg.norm(project(view["points"], rv, tv, k, d) - view["pixels"], axis=1)


def quaternion_xyzw(rotation):
    rv = cv2.Rodrigues(rotation)[0].ravel()
    angle = np.linalg.norm(rv)
    if angle < 1e-12:
        return [0., 0., 0., 1.]
    return [*map(float, rv / angle * np.sin(angle / 2)), float(np.cos(angle / 2))]


def criterion(kind, measured, limit, upper=False):
    passed = bool(np.isfinite(measured) and (measured <= limit if upper else measured >= limit))
    return {"kind": kind, "passed": passed, "measured": float(measured), "limit": float(limit)}


def calibrate(directory, board, configuration, observations, world_names, validation_every=4, revision=1):
    """Return a contract profile and aggregate report; reject any failed gate."""
    if validation_every < 2 or revision < 1 or len(world_names) < 4 or len(set(world_names)) != len(world_names):
        raise ValueError("need at least four independent stationary world views")
    views, size = detect_views(directory, board, observations)
    if configuration["resolution"] != {"width": size[0], "height": size[1]}:
        raise ValueError("configuration resolution differs from stills")
    by_name = {v["name"]: v for v in views}
    worlds = [by_name[n] for n in world_names]
    moving = [v for v in views if v["name"] not in world_names]
    fit = [v for i, v in enumerate(moving) if i % validation_every != 0]
    validation = [v for i, v in enumerate(moving) if i % validation_every == 0]
    if len(fit) < 8 or len(validation) < 4:
        raise ValueError("need at least eight fit and four validation moving views")
    k, d = fit_intrinsics(fit, size)
    # Fit only three or more stationary views; the final world view is held out.
    world_fit, world_validation = worlds[:-1], worlds[-1]
    points = np.concatenate([v["points"] for v in world_fit])
    pixels = np.concatenate([v["pixels"] for v in world_fit])
    r, t, _ = pose({"points": points, "pixels": pixels}, k, d)
    world_poses = [pose(v, k, d)[:2] for v in world_fit]
    center = -r.T @ t
    center_spread = max(np.linalg.norm(-rr.T @ tt - center) for rr, tt in world_poses)
    rotation_spread = max(rotation_difference(rr, r) for rr, _ in world_poses)
    # Validation views never contribute to intrinsic fitting; their nuisance pose
    # is estimated with fixed intrinsics, as in standard intrinsic cross-validation.
    residuals = [pose(v, k, d)[2] for v in validation]
    world_residuals = np.linalg.norm(project(world_validation["points"], cv2.Rodrigues(r)[0],
                                            t, k, d) - world_validation["pixels"], axis=1)
    residuals.append(world_residuals)
    stats = statistics(np.concatenate(residuals))
    world_stats = statistics(world_residuals)
    moving_poses = [pose(v, k, d)[:2] for v in moving]
    normals = [rr[:, 2] for rr, _ in moving_poses]
    angle_spread = max(np.arccos(np.clip(np.dot(a, b), -1., 1.)) for a in normals for b in normals)
    depth_range = float(np.ptp([tt[2] for _, tt in moving_poses]))
    # Measure spread on fit and held-out views separately, so either partition
    # cannot hide narrow validation coverage.
    def coverage(partition):
        pixels = np.concatenate([v["pixels"] for v in partition])
        cells = {(min(3, int(u * 4 / size[0])), min(2, int(v * 3 / size[1]))) for u, v in pixels}
        return len(cells) / 12
    occupancy = min(coverage(fit), coverage(validation))
    all_pixels = np.concatenate([v["pixels"] for v in views])
    bounds = bool(((all_pixels >= 0) & (all_pixels < np.array(size))).all())
    span = min(max(v["time_s"] for v in part) - min(v["time_s"] for v in part)
               for part in [fit, validation, worlds])
    scale = size[1] / 720
    criteria = [criterion("ReprojectionMedian", max(stats["median_px"], world_stats["median_px"]), 2 * scale, True),
                criterion("ReprojectionP95", max(stats["p95_px"], world_stats["p95_px"]), 5 * scale, True),
                criterion("FitFrameCount", len(fit), 8),
                criterion("ValidationFrameCount", len(validation), 4),
                criterion("Coverage", occupancy, .5),
                criterion("DepthRange", depth_range, .3),
                criterion("ViewingAngleSpread", angle_spread, np.deg2rad(15)),
                criterion("PositiveDepth", 1, 1), criterion("ImageBounds", int(bounds), 1),
                criterion("StableCenter", center_spread, .02, True),
                criterion("StableRotation", rotation_spread, np.deg2rad(2), True),
                criterion("StabilitySubsets", len(world_fit), 3),
                criterion("ObservationTimeSpan", span, 1)]
    # Check camera geometry under independent temporal intrinsic refits; a small
    # reprojection error alone may conceal a poorly constrained focal length.
    subsets = np.array_split(fit, 3)
    refit_centers, refit_angles, focal_changes = [], [], []
    for subset in subsets:
        kk, dd = fit_intrinsics(list(subset), size)
        rr, tt, _ = pose({"points": points, "pixels": pixels}, kk, dd)
        refit_centers.append(float(np.linalg.norm(-rr.T @ tt - center)))
        refit_angles.append(rotation_difference(rr, r))
        focal_changes.append(float(max(abs(kk[0, 0] / k[0, 0] - 1), abs(kk[1, 1] / k[1, 1] - 1))))
    criteria[9] = criterion("StableCenter", max(center_spread, *refit_centers), .02, True)
    criteria[10] = criterion("StableRotation", max(rotation_spread, *refit_angles), np.deg2rad(2), True)
    report = {"fit_views": len(fit), "validation_views": len(validation), "world_views": len(worlds),
              "validation_reprojection": stats, "world_validation_reprojection": world_stats,
              "fit_coverage": coverage(fit), "validation_coverage": coverage(validation),
              "angle_spread_degrees": float(np.rad2deg(angle_spread)), "depth_range_m": depth_range,
              "subset_focal_relative_change_max": max(focal_changes), "criteria": criteria,
              "axis_mapping": "world=(board_x,-board_y,-board_z); camera=R_board*diag(1,-1,-1)*world+t_board"}
    passed = all(c["passed"] for c in criteria) and max(focal_changes) <= .05
    # A folded/non-invertible distortion model or inaccurate core inverse is unsafe
    # even if corner reprojection near the board is small.
    u, v = np.meshgrid(np.linspace(0, size[0] - 1, 25), np.linspace(0, size[1] - 1, 19))
    pixels_grid = np.column_stack([u.ravel(), v.ravel()])
    normalized = cv2.undistortPointsIter(pixels_grid.reshape(-1, 1, 2), k, d, None, None,
                                        (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 100, 1e-12)).reshape(-1, 2)
    core = rust_example("intrinsics_json", {"intrinsics": intrinsics_json(k, d, size, revision),
                        "normalized_points": normalized.tolist(), "pixels": pixels_grid.tolist()})
    inverse_error = float(np.max(np.linalg.norm(np.array(core["undistorted"]) - normalized, axis=1)))
    projection_error = float(np.max(np.linalg.norm(np.array(core["distorted"]) - pixels_grid, axis=1)))
    radius = np.linspace(0, np.linalg.norm(normalized, axis=1).max(), 1000)
    k1, k2, _, _, k3 = d.ravel()
    radial_derivative = 1 + 3*k1*radius**2 + 5*k2*radius**4 + 7*k3*radius**6
    report.update(core_inverse_max_normalized=inverse_error, image_grid_roundtrip_max_px=projection_error,
                  radial_derivative_min=float(radial_derivative.min()))
    passed = passed and inverse_error < 1e-6 and projection_error < .01 and radial_derivative.min() > 0
    report["passed"] = bool(passed)
    profile = {"configuration": configuration, "intrinsics": intrinsics_json(k, d, size, revision),
               "extrinsics": {"rotation": quaternion_xyzw(r @ BOARD_TO_WORLD), "translation": t.tolist()},
               "quality": {"passed": bool(passed), "validation_reprojection": stats, "criteria": criteria},
               "created_at": datetime.now(timezone.utc).isoformat(timespec="seconds").replace("+00:00", "Z")}
    return profile, report


def validate_roundtrip(profile):
    with tempfile.TemporaryDirectory(prefix="calibration-profile-") as directory:
        path = Path(directory) / "profile.json"
        path.write_text(json.dumps(profile, allow_nan=False), encoding="utf-8")
        canonical = rust_example("validate_profile", arguments=[path])
    if canonical != profile:
        raise RuntimeError("Rust serde round-trip differs")
    return canonical


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    board_arguments(parser)
    parser.add_argument("--images", type=Path, required=True)
    parser.add_argument("--observations", type=Path, required=True,
                        help="JSON object mapping image basenames to distinct capture times in seconds")
    parser.add_argument("--configuration", type=Path, required=True)
    parser.add_argument("--world-view", nargs="+", required=True,
                        help="at least four stills of the UNMOVED board; final one held out")
    parser.add_argument("--validation-every", type=int, default=4)
    parser.add_argument("--revision", type=int, default=1)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists() or args.report.exists() or args.output.resolve() == args.report.resolve():
        raise ValueError("output destinations must be distinct and new")
    profile, report = calibrate(args.images, make_board(args),
                                json.loads(args.configuration.read_text(encoding="utf-8")),
                                json.loads(args.observations.read_text(encoding="utf-8")),
                                args.world_view, args.validation_every, args.revision)
    canonical = None
    if report["passed"]:
        try:
            canonical = validate_roundtrip(profile)
            report["rust_profile_validation"] = "passed"
        except RuntimeError:
            report["passed"] = False
            report["rust_profile_validation"] = "failed"
    args.report.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    if not report["passed"]:
        raise ValueError("quality gates failed; no profile written")
    args.output.write_text(json.dumps(canonical, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print("Calibration passed; profile validated by Rust; local aggregate report written")


if __name__ == "__main__":
    safe_main(main)
