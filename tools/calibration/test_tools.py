"""Focused synthetic boundary and refusal tests; no real images or hardware."""
import argparse
import copy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import cv2
import numpy as np

from charuco_calibrate import BOARD_TO_WORLD, detect_views, validate_roundtrip
from common import (RustInputRejected, board_arguments, intrinsics_json, make_board,
                    project, rust_example, statistics)
from render_synthetic import render_dataset


class ToolTests(unittest.TestCase):
    def test_metric_world_mapping_matches_opencv_and_rust_pnp(self):
        board = np.array([[x, y, 0.] for x in [0., .1, .2] for y in [0., .1, .2]])
        world = board @ BOARD_TO_WORLD.T
        rv, tv = np.array([.2, -.3, .1]), np.array([-.1, -.1, 1.2])
        k = np.array([[450., 0, 320.], [0, 455., 180.], [0, 0, 1.]])
        d = np.array([-.1, .02, .001, -.001, .002])
        pixels = project(board, rv, tv, k, d)
        solution = rust_example("pnp_json", {"intrinsics": intrinsics_json(k, d, (640, 360)),
                                "model_points": world.tolist(), "image_points": pixels.tolist()})
        rotation = np.array(solution["rotation_matrix"]).reshape(3, 3, order="F")
        np.testing.assert_allclose(rotation, cv2.Rodrigues(rv)[0] @ BOARD_TO_WORLD, atol=1e-7)
        np.testing.assert_allclose(solution["extrinsics"]["translation"], tv, atol=1e-7)
        self.assertLess(solution["residual_statistics"]["max_px"], 1e-6)
        self.assertAlmostEqual(np.linalg.det(BOARD_TO_WORLD), 1.)

    def test_duplicate_captures_and_path_escape_are_refused(self):
        parser = argparse.ArgumentParser()
        board_arguments(parser)
        board = make_board(parser.parse_args([]))
        image = board.generateImage((700, 500), marginSize=20)
        with tempfile.TemporaryDirectory(prefix="calibration-test-") as directory:
            root = Path(directory)
            cv2.imwrite(str(root / "first.png"), image)
            cv2.imwrite(str(root / "second.png"), image)
            with self.assertRaisesRegex(ValueError, "duplicate"):
                detect_views(root, board, {"first.png": 0., "second.png": 1.})
            with self.assertRaisesRegex(ValueError, "manifest"):
                detect_views(root, board, {"../outside.png": 0.})

    def test_profile_serde_and_tampered_quality_are_checked_by_rust(self):
        upper = {"ReprojectionMedian": 2., "ReprojectionP95": 5.,
                 "StableCenter": .02, "StableRotation": .035}
        lower = {"FitFrameCount": 8., "ValidationFrameCount": 4., "Coverage": .5,
                 "DepthRange": .3, "ViewingAngleSpread": .26, "PositiveDepth": 1.,
                 "ImageBounds": 1., "StabilitySubsets": 3., "ObservationTimeSpan": 1.}
        criteria = [{"kind": key, "passed": True, "measured": 0., "limit": value}
                    for key, value in upper.items()]
        criteria += [{"kind": key, "passed": True, "measured": value, "limit": value}
                     for key, value in lower.items()]
        k = np.array([[900., 0, 640.], [0, 905., 360.], [0, 0, 1.]])
        profile = {"configuration": {"camera": {"device": 0, "index": 0}, "lens_id": "test-lens",
                    "resolution": {"width": 1280, "height": 720},
                    "crop": {"x": 0, "y": 0, "width": 1280, "height": 720},
                    "focus": {"Manual": {"distance_m": 2.}}},
                   "intrinsics": intrinsics_json(k, np.zeros(5), (1280, 720)),
                   "extrinsics": {"rotation": [0., 0., 0., 1.], "translation": [0., 0., 2.]},
                   "quality": {"passed": True, "criteria": criteria,
                               "validation_reprojection": statistics([0., 0., 0.])},
                   "created_at": "2026-10-07T00:00:00Z"}
        self.assertEqual(validate_roundtrip(profile), profile)
        for mutation in ["missing_gate", "unlocked_focus", "pixel_tail", "unnormalized_rotation"]:
            invalid = copy.deepcopy(profile)
            if mutation == "missing_gate":
                invalid["quality"]["criteria"].pop()
            elif mutation == "unlocked_focus":
                invalid["configuration"]["focus"] = "Auto"
            elif mutation == "pixel_tail":
                invalid["quality"]["validation_reprojection"] = statistics([1., 1., 10.])
            else:
                invalid["extrinsics"]["rotation"] = [0., 0., 0., 2.]
            with self.assertRaises(RustInputRejected, msg=mutation):
                validate_roundtrip(invalid)

    def test_bad_local_json_and_unsupported_pnp_are_refused(self):
        k = np.array([[900., 0, 640.], [0, 905., 360.], [0, 0, 1.]])
        with self.assertRaises(RustInputRejected):
            rust_example("pnp_json", {"intrinsics": intrinsics_json(k, np.zeros(5), (1280, 720)),
                        "model_points": [[0., 0., 0.]] * 4, "image_points": [[0., 0.]] * 4})
        with tempfile.TemporaryDirectory(prefix="calibration-test-") as directory:
            path = Path(directory) / "invalid.json"
            path.write_text(json.dumps({"quality": {"passed": True}}), encoding="utf-8")
            with self.assertRaises(RustInputRejected):
                rust_example("validate_profile", arguments=[path])

    def test_shifted_world_holdout_writes_failing_report_without_profile(self):
        parser = argparse.ArgumentParser()
        board_arguments(parser)
        args = parser.parse_args([])
        args.views, args.distortion = 48, False
        with tempfile.TemporaryDirectory(prefix="calibration-refusal-") as directory:
            root = Path(directory)
            _, _, _, worlds = render_dataset(root, args)
            path = root / worlds[-1]
            image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
            shifted = cv2.warpAffine(image, np.array([[1., 0., 30.], [0., 1., 0.]]),
                                     (1280, 720), borderValue=245)
            cv2.imwrite(str(path), shifted)
            result = subprocess.run([sys.executable, str(Path(__file__).with_name("charuco_calibrate.py")),
                        "--images", str(root), "--observations", str(root / "observations.json"),
                        "--configuration", str(root / "configuration.json"),
                        "--output", str(root / "profile.json"), "--report", str(root / "report.json"),
                        "--world-view", *worlds], capture_output=True, text=True, timeout=180)
            self.assertNotEqual(result.returncode, 0)
            self.assertFalse((root / "profile.json").exists())
            report = json.loads((root / "report.json").read_text(encoding="utf-8"))
            self.assertFalse(report["passed"])
            failed = {c["kind"] for c in report["criteria"] if not c["passed"]}
            self.assertIn("ReprojectionMedian", failed)
            self.assertGreater(report["world_validation_reprojection"]["median_px"], 20.)


if __name__ == "__main__":
    unittest.main()
