# Local calibration developer tools

These tools use OpenCV through a small Python boundary for experiments and profile
generation. Python is **not** an application runtime dependency. They never open a
camera, record video/audio, or access the network. Supply still images that you
deliberately captured, with the camera and its geometry settings fixed.

## Setup

From the repository root, with Python 3.12 and the pinned Rust toolchain available:

```powershell
python -m venv tools/calibration/.venv
tools/calibration/.venv/Scripts/python -m pip install --no-index --find-links <local-wheel-directory> -r tools/calibration/requirements.txt
cargo build --offline -p mocap-calibration --examples
```

`requirements.txt` pins OpenCV contrib headless 4.12.0.88 and NumPy 2.2.6. Supply
the wheels locally. The examples use existing workspace dependencies only.
On other operating systems use `.venv/bin/python`. All Rust subprocesses run from
the workspace root, offline, with `target/calibration-tools`; there is no external fallback.

## Print and measure a board

```powershell
tools/calibration/.venv/Scripts/python tools/calibration/print_board.py --output local/board.svg --squares-x 7 --squares-y 5 --square-m 0.04 --marker-m 0.03
```

Create the destination directory first. SVG has physical dimensions in millimetres;
PNG is also supported but has no reliable physical print scale. Print at 100%,
disable fit-to-page, add white paper margins, and **measure the printed square and
marker sizes**. Pass those measured sizes to calibration. The default board uses
`DICT_4X4_50`; printing, detection, and rendering must use the same dictionary,
dimensions, marker ratio, and OpenCV board layout. Existing files are refused.

## Capture and calibrate deliberately

Capture at least 12 moving-board views: at least eight fit views and four held-out
views. In practice use many more (the synthetic test uses 72). Vary tilt, depth,
and image position, including the image edges. Keep the camera, resolution,
sensor crop, lens and locked/manual focus unchanged. Images must be unmirrored
and retain their original distortion; do not rescale, rotate, or crop them later.
Every supplied image needs at least eight ChArUco corners and the same resolution.

Additionally place the board at the designated **world position** and keep it
completely unmoved while capturing at least four distinct stills over at least
one second. Keep this world position common across cameras. The first three or
more world views fit the camera transform and estimate its repeatability; the
last is held out to test the fixed transform. This is essential: moving-board
poses cannot establish whether the camera extrinsic transform is stable.

Create a local observation manifest: a JSON object mapping each image basename to
its actual capture time in seconds on one monotonic timeline. Include the moving
and world images, use distinct times, and do not invent capture times. Example:

```json
{"view000.png": 0.0, "view001.png": 0.8, "world0.png": 30.0, "world1.png": 30.5, "world2.png": 31.0, "world3.png": 31.5}
```

This short example illustrates the format only; it has insufficient views.
Byte-identical images and reused timestamps are rejected. All files must be
immediate members of the selected image directory. This cannot prove that a user
has not duplicated or relabelled a capture with altered pixels.

Create a camera configuration JSON in the Rust `CameraConfiguration` serde format:

```json
{
  "camera": {"device": 0, "index": 0},
  "lens_id": "lens-a",
  "resolution": {"width": 1280, "height": 720},
  "crop": {"x": 0, "y": 0, "width": 1280, "height": 720},
  "focus": {"Locked": {"setting_id": "fixed-focus-a"}}
}
```

Use the actual paired device id and camera index locally. `device` is a JSON u64
number in this Rust format, not the pairing API's decimal string. The crop is the
actual sensor crop, not a guessed all-zero placeholder. Manual focus uses
`{"Manual":{"distance_m":2.0}}`. `"Auto"` and `"Unknown"` are refused by Rust.

```powershell
tools/calibration/.venv/Scripts/python tools/calibration/charuco_calibrate.py --images local/stills --observations local/observations.json --configuration local/camera.json --world-view world0.png world1.png world2.png world3.png --square-m 0.04 --marker-m 0.03 --output local/profile.json --report local/quality.json
```

The moving views are sorted by capture time; every fourth is held out (configurable
with `--validation-every`). World views never enter intrinsic fitting. Held-out
moving views estimate their nuisance board poses with frozen fitted intrinsics;
they never update the intrinsics. The final world view instead tests the fixed
world transform without a per-view pose refit. No validation image enters the
temporal intrinsic refits. The tool checks:

- Validation median <= 2 px and p95 <= 5 px, multiplied by image height / 720;
  the world holdout must pass separately so moving views cannot dilute its error.
- At least eight fit and four validation moving views; at least three world fit
  views and one independent world holdout; at least one second in each partition.
- At least half the 4x3 image grid occupied in **each** moving partition,
  depth range >= 0.3 m and viewing-normal spread >= 15 degrees.
- Positive depth, image bounds, and stationary-world camera center/rotation
  repeatability <= 0.02 m / 2 degrees.
- Three temporal intrinsic refits; world center/rotation changes <= 0.02 m /
  2 degrees and focal relative changes <= 5%.
- Positive sampled radial derivative, full-image distortion round-trip <= 0.01 px,
  and core inverse agreement with a converged OpenCV inverse < 1e-6 normalized units.

These are conservative design gates, not a guarantee of body tracking accuracy.
Coverage and depth/angle spread are measured on detected corners/estimated board
poses. The aggregate report contains no source paths or images. Failed measurable
gates write a **failing report only**; no profile is written. Invalid inputs may
fail before a report can be computed. Outputs must be new, distinct paths, avoiding
an old passing profile being mistaken for the failed result. `--revision` sets
the intrinsics revision (default 1); increase it on every recalibration.

The passing profile is sent to `validate_profile` for Rust checks and an exact
serde round-trip before it is written. Only the Rust `CalibrationProfile` fields
are emitted; extra diagnostics remain in the separate report.

### Exact world convention

The world origin is the top-left **outer board corner**, as defined by OpenCV
ChArUco object points. Board coordinates are metres, +X right, +Y down, +Z forward.
Convert to the internal right-handed +Y-up convention with the proper rotation
`D = diag(1,-1,-1)`:

```text
world = D * board = (board_x, -board_y, -board_z)
camera = R_board * D * world + t_board
```

`det(D)=+1`; it is a 180-degree rotation about X, not a reflection. The saved
extrinsics are world-to-camera. Rust nalgebra serde quaternions use `[x,y,z,w]`;
vectors are `[x,y,z]`. The world board is usually vertical, with world +Y above
its origin. It does not establish the VR floor or alignment. The independent
board-to-VR rigid alignment remains required.

## Cross-check and synthetic end-to-end tests

```powershell
tools/calibration/.venv/Scripts/python tools/calibration/crosscheck_pnp.py --summary target/calibration-tools/crosscheck.json
tools/calibration/.venv/Scripts/python tools/calibration/render_synthetic.py --summary target/calibration-tools/charuco-undistorted.json
tools/calibration/.venv/Scripts/python tools/calibration/render_synthetic.py --distortion --summary target/calibration-tools/charuco-distorted.json
tools/calibration/.venv/Scripts/python tools/calibration/test_tools.py
```

`crosscheck_pnp.py` tests 120 seeded planar/non-planar cases, Brown-Conrady
distortion, pixel noise, distance/angle changes, and explicit degeneracies. It
compares Rust with both OpenCV ITERATIVE and SQPNP and compares core distortion
with `projectPoints` and `undistortPoints` (default and converged iterations).
Infrastructure failures abort rather than being counted as solver rejections.
The report command succeeds when measurement completes; inspect
`rust_trust_gate_passed`. `--strict` exits nonzero when that gate fails. Current
synthetic findings include Rust numerical failures; see
[`calibration-crosscheck.md`](../../specs/p0/calibration-crosscheck.md) before trusting it.

The renderer uses `CharucoBoard.generateImage`, perspective warps at twice the
output resolution, area downsampling, optional distortion remapping, blur and
independent read noise. It runs the calibration CLI, including Rust validation,
and compares intrinsics, world pose and image-field projection with known truth.
Truth tolerances (1.5% focal, 5 px principal/projection, 0.015 rad rotation,
0.015 m center) account for raster/corner bias and are **separate** from the
held-out 2/5 px gates. The final report records actual errors; low held-out
residuals do not prove accurate intrinsics. Generated images are automatically
deleted with the temporary directory. `--output-dir` is an explicit opt-in to
keep synthetic images for inspection; choose a gitignored local directory.

Rust examples also work directly:

```powershell
Get-Content local/pnp-input.json -Raw | cargo run -q --offline -p mocap-calibration --example pnp_json
cargo run -q --offline -p mocap-calibration --example validate_profile -- local/profile.json
```

`pnp_json` accepts `{intrinsics, model_points, image_points}`, where points are
arrays of `[x,y,z]` and `[u,v]`. It returns extrinsics, column-major rotation
matrix and residual statistics. `intrinsics_json` accepts
`{intrinsics, normalized_points, pixels}` and returns distorted pixels and
undistorted normalized coordinates. These are explicitly invoked developer data
interfaces, not normal application logs. Failed examples return nonzero with
sanitized messages and no input coordinates.

## Privacy and limits

Images stay local and are never copied into profiles or uploaded. Tools only
read the supplied stills. Saving profiles/reports/printable boards requires explicit
output paths; synthetic images persist only with an explicit `--output-dir`.
Delete stills, temporary datasets, camera metadata and profiles when no longer
needed. Calibration profiles describe camera/room geometry; treat them as private.
Keep all real images and generated artifacts outside tracked source paths.

This is a five-coefficient Brown-Conrady pinhole workflow, not fisheye, rolling
shutter correction, self-calibration, or proof of a fixed physical camera. Board
flatness, print scaling, accurate focus/crop metadata, separate captures and
stationary world placement remain user responsibilities. Radial monotonicity
is sampled; it is not a mathematical proof of a globally bijective tangential
model. Core inverse agreement is checked only on a finite image grid. Synthetic
noise cannot represent real blur, lighting, lens effects, compression or detection
failure modes. Cameras, GPU, Quest, phones, VRChat, absolute body accuracy and
real-camera calibration are **unverified**.

OpenCV reference documentation:
[camera calibration](https://docs.opencv.org/4.12.0/d9/d0c/group__calib3d.html) and
[ChArUco detection](https://docs.opencv.org/4.12.0/df/d4a/tutorial_charuco_detection.html).
