# Head and hand evaluation

**Synthetic data — not a real-world accuracy measurement.** Final aggregates: [head-hand.json](head-hand.json) and [handfit-sweep.json](handfit-sweep.json). Before-fit snapshots: [ordinary 4 px noise](handfit-before.json) and [resolution/distance sweep](handfit-sweep-before.json).

The production articulated hand fit replaces independent point reconstruction. The same fixtures, seeds, camera calibration and accuracy window are used before/after. No truth or fitted alignment is supplied to fusion. All reported errors include available held and anatomically inferred estimates; missing samples are counted separately. Consequently, before/after conditional distributions can contain different samples.

## Original-noise comparison

Six ordinary 12-second fixtures retain nested front/side/back/opposite-side cameras (1/2/4 cameras), exact calibration, 720p images, 30 Hz capture, nominal 20 ms delivery polled at 60 Hz, and 60 Hz fusion. Independent body/face/hand Gaussian noise is 1/3/4 px, detail dropout 5%, and detail self-occlusion radius 2 px. Accuracy starts at 1.25 s: 646 frames, 3,230 possible tips per hand, 6,460 possible joint angles per hand, and 646 possible curl samples per finger. Hands cycle open/fist/point with wrist rotation; VR fixtures supply only the head, without wrist controllers.

The following before/after rows use **no VR**; L / R are anatomical sides. Absolute world tip error remains the primary position metric. Wrist-relative diagnostics subtract each predicted/true wrist separately, with no rotation or scale fit, and were added after the baseline capture.

| Cameras | Absolute tip p95 before → after L / R mm | Joint-angle p95 before → after L / R ° | Wrist-relative tip p95 after L / R mm | Missing tips before → after L / R |
|---:|---|---|---|---|
| 1 | 88.77 / 81.19 → 67.21 / 77.60 | 103.71 / 101.34 → 38.54 / 41.87 | 66.71 / 77.16 | 1342 / 1226 → 0 / 0 |
| 2 | 46.31 / 42.42 → 28.55 / 26.01 | 107.12 / 104.57 → 35.15 / 33.88 | 30.23 / 27.54 | 93 / 46 → 0 / 0 |
| 4 | 34.07 / 34.37 → 19.06 / 20.04 | 90.50 / 92.57 → 27.41 / 28.14 | 20.03 / 21.06 | 2 / 14 → 0 / 0 |

Four-camera per-finger curl p95, ordered **thumb, index, middle, ring, little**:

| Side | Before ° | After ° |
|---|---|---|
| L | 196.9, 174.5, 160.5, 158.5, 176.9 | 39.2, 36.4, 30.9, 28.9, 33.1 |
| R | 200.2, 217.5, 148.8, 165.8, 190.9 | 44.4, 31.1, 32.2, 35.5, 33.8 |

All ordinary after-fit fingers have 646 curl samples; the JSON retains every per-finger availability count. A whole finger can now be inferred when an individual detail point is absent. More available samples do not establish better measurement quality.

## Metric audit

The previous approximately 90° four-camera joint-angle p95 was not an interior-angle/complement or radians/degrees error. The metric measures nonthumb PIP/DIP and thumb MCP/IP: the absolute difference of interior angles equals the absolute difference of their complementary flexions. Tests verify this equivalence, rigid-transform/scale invariance, and degenerate/nonfinite rejection. At 3 m/720p, 20–40 mm phalanges project to only about 6–13 px before foreshortening; independent 4 px endpoint noise can therefore dominate a joint angle. This synthetic sensitivity does not characterize a real detector.

Geometric curl is the **sum of three unsigned 3D bends**, computed from points rather than the fitter's parameter: nonthumb MCP compares palm distal wrist→middle MCP with the proximal phalanx, followed by PIP/DIP; thumb uses wrist→CMC versus CMC→MCP, then MCP/IP. The thumb base definition is a geometric proxy, not a normalized gesture parameter. The palm-referenced base bend includes abduction: this is not exact signed sagittal flexion or the fitter's angle sum. Curl can cancel opposing joint errors; the original joint-angle metric is therefore retained. Neither metric measures phalanx twist or distinguishes signed hyperextension. Missing palm/finger points make curl unavailable, never a zero error.

## Resolution and distance sweep

The separate crop-refinement sweep **assumes** independent hand sigma **1.5 full-image px**; no detector or crop pipeline was measured. Other timing/noise/dropout settings match the ordinary fixture. The same body-center camera aim is retained at every distance. Truth hand-span values are projected bounding-box diagonals pooled over four cameras and 646 evaluated frames; they describe apparent size, without opaque-surface visibility.

| Setting | Images | Ring radius | Projected hand span p50 L / R px |
|---|---|---:|---:|
| small | 1280×720 | 3.0 m | 51.1 / 55.3 |
| medium | 1920×1080 | 2.0 m | 112.6 / 122.1 |
| large | 1920×1080 | 1.0 m | 220.2 / 231.2 |

| Setting | Cameras | Absolute tip p95 before → after L / R mm | Joint-angle p95 before → after L / R ° | Wrist-relative tip p95 after L / R mm | Missing tips before → after L / R |
|---|---:|---|---|---|---|
| small | 1 | 76.60 / 64.58 → 38.25 / 60.20 | 77.81 / 81.84 → 21.87 / 22.37 | 39.66 / 61.86 | 400 / 415 → 0 / 0 |
| small | 2 | 29.42 / 23.92 → 13.69 / 13.48 | 63.93 / 53.60 → 20.56 / 20.17 | 16.72 / 16.47 | 31 / 0 → 0 / 0 |
| small | 4 | 16.94 / 17.01 → 9.98 / 10.89 | 34.56 / 33.74 → 17.13 / 18.16 | 11.46 / 12.29 | 0 / 0 → 0 / 0 |
| medium | 1 | 543.85 / 540.91 → 531.51 / 537.31 | 44.46 / 47.89 → 18.09 / 19.67 | 48.50 / 80.87 | 22 / 58 → 0 / 0 |
| medium | 2 | 12.88 / 10.15 → 7.22 / 7.15 | 29.87 / 26.98 → 13.80 / 12.16 | 8.46 / 8.24 | 4 / 0 → 0 / 0 |
| medium | 4 | 7.33 / 7.60 → 5.67 / 5.87 | 15.99 / 16.79 → 10.31 / 10.41 | 6.25 / 6.40 | 0 / 0 → 0 / 0 |
| large | 1 | n/a / n/a → 1546.32 / 1541.98 | n/a / n/a → 51.46 / 51.57 | 113.12 / 98.18 | 3230 / 3230 → 0 / 0 |
| large | 2 | 6.93 / 5.58 → 5.30 / 4.74 | 21.34 / 18.29 → 9.34 / 7.64 | 5.68 / 5.05 | 0 / 0 → 0 / 0 |
| large | 4 | 4.86 / 4.76 → 4.61 / 4.31 | 7.48 / 7.74 → 7.27 / 6.57 | 4.68 / 4.56 | 0 / 0 → 0 / 0 |

At 2 m/1080p, the single-camera absolute hand position remains wrong by about 0.53 m despite a smaller wrist-relative error. At 1 m, cropped body observations break the monocular body-depth initialization: after-fit absolute tips are about 1.54 m wrong, with roughly 0.10 m wrist-relative error. The before-fit 1 m single-camera case omitted every tip/curl; its missing error is **n/a**, not zero. The fitter's increased availability here is not an accuracy success. Full-body monocular anchors, hand visibility and close-up capture require real-data validation.

Four-camera per-finger curl p95 (thumb, index, middle, ring, little); 1/2-camera values and all missing counts remain in the linked JSON:

Under these synthetic assumptions, medium/large hands with 2–4 cameras are candidates for coarse avatar curl/open-close control (joint-angle p95 about 7–14°). Small full-body hands remain about 17–22°, and the original 4 px noise case remains about 27–28° with four cameras; these do not support precise articulation. Single-camera depth and occlusion remain unreliable. These are interpretations of synthetic results; real-world usability is **unverified**.

| Setting | Side | Before ° | After ° |
|---|---|---|---|
| small | L | 68.7, 68.3, 42.3, 42.7, 53.4 | 27.3, 22.9, 18.0, 15.4, 27.7 |
| small | R | 68.6, 62.7, 57.5, 51.3, 67.1 | 23.7, 20.8, 18.8, 17.6, 30.2 |
| medium | L | 24.7, 37.5, 19.8, 20.1, 22.9 | 9.1, 10.5, 9.1, 9.6, 11.1 |
| medium | R | 27.9, 38.8, 24.5, 24.0, 27.6 | 9.4, 9.6, 8.7, 9.9, 11.1 |
| large | L | 8.0, 15.8, 7.3, 8.2, 9.6 | 5.3, 7.3, 6.2, 6.1, 6.8 |
| large | R | 10.8, 16.9, 8.9, 8.8, 13.4 | 6.4, 4.6, 5.1, 5.6, 6.0 |

## Head and faults

All seven head-error distributions exactly match the pre-fit baseline. Ordinary camera-only head p50/p95 are 3.46/6.60°, 3.01/5.82°, 2.60/4.73° at 1/2/4 cameras; every ordinary source is Face. VR head p50/p95 remains 0.40/0.55° at all camera counts, source Vr, with no missing heads. VR input is noiseless with a 10 ms motion delay, so this does not measure hardware accuracy.

Four-camera, no-VR faults:

| Window | Head p95 ° | Face / Body frames | Absolute tip p95 after L / R mm | Missing tips after L / R |
|---|---:|---:|---:|---:|
| 3–5 s: one camera hand swap | 5.15 | 120 / 0 | 16.96 / 18.06 | 0 / 0 |
| 6–7.5 s: all face details absent | 4.18 | 2 / 88 | 19.94 / 19.70 | 0 / 0 |
| 9–9.8 s: all hands absent | 4.71 | 48 / 0 | 17.72 / 35.51 | 160 / 160 |

The fault windows have 120/90/48 frames. Body nose/eye/ear detections remain present during face-detail dropout; two outputs still use buffered Face, then 88 use Body. During all-hand dropout, bounded holds expire and absent points are omitted: each hand has 240 possible tips in that window.

## CPU timing

Three consecutive release runs were made after the other validation builds/tests stopped. Each paired ablation runs the same production engine with identical body observations and detail vectors cleared/intact. Each 36-second fixture has 1.25 s warmup and 2,086 measured steps. Only `step_into` is timed; capture, inference, observation creation/ingest, transport and output sending are excluded. The baseline includes body-derived head fallback.

The increment conservatively combines face-derived head estimation and hands; it is **not an isolated hand-fitter timer**.

| Run | No details p50 / p95 ms | Details p50 / p95 ms | Added p95 ms |
|---:|---:|---:|---:|
| 1 | 0.0493 / 0.1852 | 0.2803 / 0.4187 | 0.2335 |
| 2 | 0.0229 / 0.1688 | 0.1719 / 0.3212 | 0.1524 |
| 3 | 0.0238 / 0.1791 | 0.1462 / 0.3292 | 0.1501 |

All three post-validation repeats meet the **<0.3 ms added p95** target for this synthetic step-only fixture. This is not a camera/GPU performance claim; wall time remains sensitive to OS scheduling and other processes. The final ordinary JSON retains run 3 rather than selecting the fastest run. All three timing aggregates are saved in [handfit-timing.json](handfit-timing.json).

## Body regression and validation

The final ordinary body suite completed all 27 scenarios. Against the pre-fit executable's direct baseline, all role and completion arrays match exactly, including native attachment metrics, modes and availability. The 378 primary body/completion position and rotation distributions contain 1,086 non-null mean/p95/sample-count values, with **zero changes**. Existing body accuracy issues remain. Full body results stay in `target/handfit-body-before.json` and `target/handfit-body-final.json`; timings vary.

Eval format check, warnings-denied all-targets Clippy and release tests passed: **44 passed, 2 ignored** (41 unit tests plus 3 integration tests). Metric tests cover angle/complement semantics, invariance, geometric curl sum and required palm/finger points, missing estimates, wrist-relative translation and availability accounting.

Integration validation reported body-fusion **67 passed, 1 ignored**, synthetic-input **31 passed**: together with eval, **142 passed, 3 ignored**. The desktop's first parallel run under load had **104 passed, 1 contact-alignment HTTP 400 failure, 3 ignored**. That individual case passed on rerun; the final serial desktop run passed **105 tests, 3 ignored**. Static privacy audit passed.

```powershell
cargo fmt -p mocap-eval -- --check
cargo clippy -p mocap-eval --all-targets --locked --offline -- -D warnings
cargo test -p mocap-eval --release --locked --offline
cargo run -p mocap-eval --release --locked --offline -- head-hand
cargo run -p mocap-eval --release --locked --offline -- hand-sweep
cargo run -p mocap-eval --release --locked --offline -- suite
```

Details use the latest camera frame without subframe interpolation. The fitter assumes generic palm shape, a forearm length prior, a low-degree-of-freedom thumb, and no phalanx twist. Whole-finger completion follows evidence with bounded holds (`completion_hold_s` defaults to 0.3 s and is capped at 0.4 s). Exact calibration, nearby generic anatomy, independent pixel noise and limited visibility assumptions favor synthetic results; individual anatomy, correlated detector bias, expressions and opaque-surface occlusion are not established. Real cameras, real crop refinement, GPU/inference load, VR devices, receivers and capture accuracy remain **unverified**.

