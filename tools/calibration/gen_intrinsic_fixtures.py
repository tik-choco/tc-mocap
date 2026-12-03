"""Offline synthetic intrinsic cross-check fixtures; never reads camera images."""
import json
from pathlib import Path

import cv2
import numpy as np


def generate(name, size, view_count, distortion, fix_k3, seed):
    rng = np.random.default_rng(seed)
    scale = size[1] / 720
    k = np.array([[900 * scale, 0, 637 * scale],
                  [0, 910 * scale, 357 * scale], [0, 0, 1.]], dtype=np.float64)
    points = np.array([[x * .065, y * .065, 0]
                       for y in range(1, 7) for x in range(1, 9)], np.float32)
    views, object_points, image_points = [], [], []
    while len(views) < view_count:
        rv = rng.uniform([-.65, -.65, -.2], [.65, .65, .2])
        r, _ = cv2.Rodrigues(rv)
        depth = rng.uniform(.95, 1.9)
        offset = rng.uniform([-.48, -.27], [.48, .27]) * depth
        t = np.array([offset[0], offset[1], depth]) - r @ points.mean(axis=0)
        pixels, _ = cv2.projectPoints(points, rv, t, k, np.array(distortion))
        pixels = pixels.reshape(-1, 2) + rng.normal(0, .2, (len(points), 2))
        if np.any(pixels < 2) or np.any(pixels >= np.array(size) - 2):
            continue
        pixels = pixels.astype(np.float32)
        object_points.append(points.copy())
        image_points.append(pixels.copy())
        views.append({"points": points.tolist(), "pixels": pixels.tolist()})
    flags = cv2.CALIB_FIX_K3 if fix_k3 else 0
    rms, fitted, d, _, _ = cv2.calibrateCamera(
        object_points, image_points, size, None, None, flags=flags,
        criteria=(cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 150, 1e-12))
    result = {"opencv_version": cv2.__version__, "noise_sigma_px": .2,
              "size": {"width": size[0], "height": size[1]}, "fix_k3": fix_k3,
              "truth": {"fx": k[0, 0], "fy": k[1, 1], "cx": k[0, 2], "cy": k[1, 2],
                        "distortion": list(distortion)},
              "opencv": {"fx": fitted[0, 0], "fy": fitted[1, 1], "cx": fitted[0, 2],
                         "cy": fitted[1, 2], "distortion": d.ravel().tolist(), "rms_px": rms},
              "views": views}
    output = Path(__file__).resolve().parents[2] / "crates/calibration/tests/fixtures"
    output.mkdir(parents=True, exist_ok=True)
    (output / f"intrinsic_{name}.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(f"{name}: views={view_count}, OpenCV={cv2.__version__}, RMS={rms:.8f} px")


if __name__ == "__main__":
    generate("pinhole", (1280, 720), 16, [0., 0., 0., 0., 0.], True, 714)
    generate("brown", (1280, 720), 32, [-.12, .035, .001, -.0008, .008], False, 715)
    generate("hd", (1920, 1080), 24, [-.08, .018, -.001, .0007, .004], False, 716)
