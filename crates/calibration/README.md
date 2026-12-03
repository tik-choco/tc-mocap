# Calibration

All geometry uses the `mocap-core` conventions: metres, right-handed world and
VR frames, world-to-camera extrinsics, optical +Z forward, and distorted pixels
of the unmirrored calibrated image. VR input must already be converted to the
internal frame. This crate performs no I/O, image recording, or logging.

The current `RustBackend` explicitly returns `Unavailable` for image board
detection and intrinsic calibration. No OpenCV backend is provided to
implement these operations. The provisional numeric routines need an OpenCV
synthetic cross-check; synthetic tests do not establish hardware or 3D accuracy.

## Fit and independently validate

1. Obtain valid intrinsics for the exact camera configuration. Specify a metric
   `Board` and the known world pose of each observed board. A fixed board is also
   supported by the fitter.
2. Build `BoardObservation`s with known world-space corners and board normals,
   distorted pixels, unique frame ids, and monotonic capture times. A moving
   board without a known world pose cannot calibrate a fixed camera here.
3. Construct `CalibrationDataset::new(fit, validation)`. Shared ids, capture
   times, and identical relabelled views are rejected. The caller must provide
   honest acquisition provenance; the API cannot identify secretly copied data
   whose ids, times, and coordinates have all been altered.
4. Call `calibrate_extrinsics`, then `quality::evaluate` on the same partition.
   Fits are immutable and bound to their exact fit observations and intrinsics.
   Validation observations never enter fitting or stability estimation.
5. Admit the camera only when the quality report passes. A saved profile match
   does not replace session, clock, camera-epoch, or reconnect validation.

Default quality gates use at least eight accepted fit frames, four validation
frames, half of a 4-by-3 image grid, 0.3 m board-center depth range, 15 degrees of
board-normal variation, one second of acquisition, positive depths, in-image
points, three temporal subsets, and at most 0.02 m / 2 degrees of pose spread.
Median and p95 held-out pixel limits are always 2 and 5 at 720p and scale with
image height. Other limits are initial design values needing measured tuning.
A stationary board alone can fit extrinsics but fails default diversity gates.
Subset spread is a diagnostic, not a calibrated confidence interval.

Planar PnP supports at least four non-collinear correspondences in an arbitrary
world plane. Spatial DLT requires at least six with sufficient spatial rank.
Refinement uses numeric Jacobians with Brown-Conrady distortion from
`mocap-core`. Strong distortion, planar ambiguities, extreme foreshortening,
near-degenerate data, or substantial incorrect correspondences can cause failure
or an inaccurate fit; failed quality gates must prevent activation.

## VR alignment and reuse

`align_to_vr` requires three or more non-collinear fit points, separate validation
point(s), and at least three samples per contact. Supply the measured controller
tip offset in its local RH frame and its measurement uncertainty. Each tip is
`position + rotation * offset`; a trimmed mean rejects isolated sample outliers.
The report records retained and all-sample scatter, metric residuals, and the
world-to-VR rigid transform. Systematic contact bias and incorrect tip offset
cannot be measured from sample scatter alone. No scale is fitted.

`CalibrationProfile` binds `CameraConfiguration` (camera key, lens, resolution,
sensor crop, locked/manual focus), intrinsics/extrinsics, quality, and a supplied
RFC3339 date. Use `to_json`/`from_json` for validated persistence and `check_current`
for exact setting matching. Autofocus or unknown focus cannot reuse a profile.
The fixed capture descriptor lacks lens/crop/focus setting identifiers; the
integration must supply them explicitly rather than inventing defaults.

## Recalibration monitoring

`RecalibrationMonitor::observe` checks reprojection against time-aligned
`IndependentSkeleton` points. The complete contributor list must exclude the
monitored camera. The caller is responsible for source attribution, independent
fusion, association, timing, sufficient geometry, and fixed sampling cadence.
Median error, clipped EWMA/CUSUM increments, and consecutive elevated frames
separate isolated spikes from persistent increases. `GeometryChanged` is latched
until `reset_after_recalibration` is called after new independent validation.

The diagnosis is heuristic: timing drift, wrong-person association, occlusion,
inference bias, or a bad reference can mimic movement. Some camera movements are
unobservable with limited point geometry; 2 cm or 2 degree detection is verified
only on the synthetic test geometry. There is no physical-motion guarantee.
