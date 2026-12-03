"""Deterministic synthetic cross-check; no camera or network access."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from common import (intrinsics_json, project, rotation_difference, rust_example,
                    safe_main, statistics, RustInputRejected)


def run(seed=20261007, count=120):
    rng = np.random.default_rng(seed)
    k = np.array([[900., 0, 640.], [0, 905., 360.], [0, 0, 1.]])
    distortions = [np.zeros(5), np.array([-.15, .035, .001, -.0007, -.004]),
                   np.array([.12, -.025, -.002, .001, .003])]
    rows = []
    for case in range(count):
        planar = case % 2 == 0
        if planar:
            points = np.array([[x, y, 0.] for y in np.linspace(-.2, .2, 5)
                               for x in np.linspace(-.3, .3, 7)])
        else:
            points = rng.uniform([-.3, -.2, -.2], [.3, .2, .2], (35, 3))
        rvec = rng.uniform(-.9, .9, 3)
        tvec = np.array([rng.uniform(-.25, .25), rng.uniform(-.15, .15),
                         [.8, 1.5, 3., 5.][(case // 2) % 4]])
        d = distortions[case % 3]
        sigma = [0., .2, .8][(case // 3) % 3]
        pixels = project(points, rvec, tvec, k, d) + rng.normal(0, sigma, (len(points), 2))
        payload = {"intrinsics": intrinsics_json(k, d, (1280, 720)),
                   "model_points": points.tolist(), "image_points": pixels.tolist()}
        row = {"case": case, "planar": planar, "noise_px": sigma, "distance_m": float(tvec[2])}
        try:
            rust = rust_example("pnp_json", payload)
            # nalgebra serializes matrices in column-major order.
            rr = np.array(rust["rotation_matrix"]).reshape(3, 3, order="F")
            rt = np.array(rust["extrinsics"]["translation"])
            row["rust"] = {"rotation_truth_rad": rotation_difference(rr, cv2.Rodrigues(rvec)[0]),
                           "translation_truth_m": float(np.linalg.norm(rt - tvec)),
                           "reprojection": rust["residual_statistics"]}
        except RustInputRejected as error:
            row["rust_error"] = error.rejection_code
        for name, flag in [("ITERATIVE", cv2.SOLVEPNP_ITERATIVE), ("SQPNP", cv2.SOLVEPNP_SQPNP)]:
            try:
                ok, rv, tv = cv2.solvePnP(points, pixels, k, d, flags=flag)
                if not ok:
                    raise ValueError("no pose")
                item = {"reprojection": statistics(np.linalg.norm(project(points, rv, tv, k, d) - pixels, axis=1)),
                        "rotation_truth_rad": rotation_difference(cv2.Rodrigues(rv)[0], cv2.Rodrigues(rvec)[0]),
                        "translation_truth_m": float(np.linalg.norm(tv.ravel() - tvec))}
                if "rust" in row:
                    item.update(rotation_difference_rad=rotation_difference(rr, cv2.Rodrigues(rv)[0]),
                                translation_difference_m=float(np.linalg.norm(rt - tv.ravel())))
                row[name] = item
            except (cv2.error, ValueError):
                row[name + "_error"] = True
        rows.append(row)
    degenerate = []
    base = np.array([[x, y, 0.] for x in [-.2, .2] for y in [-.2, .2]])
    for name, points, collapsed in [
        ("collinear", np.array([[x, 0., 0.] for x in np.linspace(-.3, .3, 8)]), False),
        ("duplicate_points", np.zeros((8, 3)), False),
        ("too_few", base[:3], False),
        ("spatial_four", np.array([[0., 0., 0.], [.2, 0., 0.], [0., .2, 0.], [0., 0., .2]]), False),
        ("collapsed_pixels", base, True),
    ]:
        pixels = np.zeros((len(points), 2)) if collapsed else project(points, np.zeros(3), np.array([0., 0., 2.]), k, np.zeros(5))
        payload = {"intrinsics": intrinsics_json(k, np.zeros(5), (1280, 720)),
                   "model_points": points.tolist(), "image_points": pixels.tolist()}
        try:
            rust_example("pnp_json", payload)
            rejected = False
        except RustInputRejected:
            rejected = True
        references = {}
        for label, flag in [("ITERATIVE", cv2.SOLVEPNP_ITERATIVE), ("SQPNP", cv2.SOLVEPNP_SQPNP)]:
            try:
                references[label] = bool(cv2.solvePnP(points, pixels, k, np.zeros(5), flags=flag)[0])
            except cv2.error:
                references[label] = False
        degenerate.append({"name": name, "rust_rejected": rejected, "opencv_returned_pose": references})
    checks = []
    for d in distortions:
        normalized = rng.uniform(-.55, .55, (500, 2))
        pixels = project(np.column_stack((normalized, np.ones(500))), np.zeros(3), np.zeros(3), k, d)
        rust = rust_example("intrinsics_json", {"intrinsics": intrinsics_json(k, d, (1280, 720)),
                            "normalized_points": normalized.tolist(), "pixels": pixels.tolist()})
        default = cv2.undistortPoints(pixels.reshape(-1, 1, 2), k, d).reshape(-1, 2)
        precise = cv2.undistortPointsIter(pixels.reshape(-1, 1, 2), k, d, None, None,
                                         (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 50, 1e-14)).reshape(-1, 2)
        checks.append({"distortion": d.tolist(),
                       "distort_max_px": float(np.max(np.linalg.norm(np.array(rust["distorted"]) - pixels, axis=1))),
                       "undistort_default_max_normalized": float(np.max(np.linalg.norm(np.array(rust["undistorted"]) - default, axis=1))),
                       "undistort_precise_max_normalized": float(np.max(np.linalg.norm(np.array(rust["undistorted"]) - precise, axis=1)))})
    comparisons = {}
    for name in ["ITERATIVE", "SQPNP"]:
        matched = [row[name] for row in rows if name in row and "rust" in row]
        comparisons[name] = {"matched": len(matched),
            "rotation_difference_max_rad": max(r["rotation_difference_rad"] for r in matched),
            "translation_difference_max_m": max(r["translation_difference_m"] for r in matched),
            "reprojection_median_difference_max_px": max(abs(row["rust"]["reprojection"]["median_px"] - row[name]["reprojection"]["median_px"]) for row in rows if name in row and "rust" in row)}
    return {"seed": seed, "cases": count, "opencv": cv2.__version__, "numpy": np.__version__,
            "rust_failures": sum("rust_error" in row for row in rows), "comparisons": comparisons,
            "degenerate": degenerate, "intrinsics": checks, "details": rows}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--summary", type=Path, required=True)
    parser.add_argument("--cases", type=int, default=120)
    parser.add_argument("--strict", action="store_true", help="exit nonzero if the synthetic Rust trust gate fails")
    args = parser.parse_args()
    if args.cases < 12:
        raise ValueError("at least twelve cases required")
    summary = run(count=args.cases)
    summary["rust_trust_gate_passed"] = bool(
        not summary["rust_failures"] and all(c["rust_rejected"] for c in summary["degenerate"]) and
        all(name in row for row in summary["details"] for name in ["ITERATIVE", "SQPNP"]) and
        summary["comparisons"]["ITERATIVE"]["rotation_difference_max_rad"] < 1e-5 and
        summary["comparisons"]["ITERATIVE"]["translation_difference_max_m"] < 1e-5 and
        summary["comparisons"]["ITERATIVE"]["reprojection_median_difference_max_px"] < 1e-4 and
        all(c["distort_max_px"] < 1e-8 and c["undistort_precise_max_normalized"] < 1e-10
            for c in summary["intrinsics"]))
    args.summary.write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(json.dumps({key: value for key, value in summary.items() if key != "details"}, indent=2))
    if args.strict and not summary["rust_trust_gate_passed"]:
        raise RuntimeError("cross-check found solver failures")


if __name__ == "__main__":
    safe_main(main)
