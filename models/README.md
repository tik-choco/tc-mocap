# USB inference models

The desktop verifies installed USB assets in a background task at startup and automatically
acquires missing or damaged files. Valid files require no network acquisition.
The admin UI shows progress, failure and retry; no acceptance click is required.
Use `--no-download` on the desktop to disable network acquisition. Existing assets still work.
Downloads run independently of capture and OSC output. For optional manual setup with Node >=24:

```powershell
node scripts/install-usb-models.mjs
```

The command prints URLs, byte sizes and terms before installing Windows x64 ONNX
Runtime DirectML 1.24.2, DirectML 1.15.4, YOLOX-tiny HumanArt person detection and
RTMW-dw-l-m 256x192 wholebody pose and optional RTMPose-m hand5 refinement. The legacy `--accept-terms` flag remains accepted
but is unnecessary. Both installers use [artifacts.json](artifacts.json) as the single source
for exact URLs, approved HTTPS redirects, archive/extracted sizes and SHA-256 hashes.
They extract only required files and skip matching files on subsequent runs. Acquisition
contacts only `www.nuget.org`, `globalcdn.nuget.org` and `download.openmmlab.com` for
these pinned files, and uploads no observations or telemetry.

Model code/weights are declared Apache-2.0 by upstream repositories. **Training-data
terms remain unverified**, including possible non-commercial/research restrictions.
Weight redistribution remains `unverified`: do not bundle these weights without a
separate review. Automatic acquisition is not a grant of rights. ONNX Runtime uses MIT;
DirectML has its own redistributable terms. Review upstream licenses before distribution.

Default paths match the desktop under `%LOCALAPPDATA%\tc-mocap` (or `data/tc-mocap`
when that variable is absent):

```text
runtime/onnxruntime.dll
runtime/onnxruntime_providers_shared.dll
runtime/DirectML.dll
models/person-detector.onnx
models/person-detector.json
models/wholebody.onnx
models/wholebody.json
models/hand.onnx
models/hand.json
```

Use `--data-dir <dir>` in setup and the desktop to change that location. For offline
setup, supply the five archive filenames listed in `models/artifacts.json`:

```powershell
node scripts/install-usb-models.mjs --from <archive-dir> --data-dir <dir>
```

The desktop uses installed defaults when runtime/model overrides are absent.
The PWA pose model is separately fetched with a pinned SHA-256 at build time by the
Pages workflow and served with WASM from the static site; its runtime does not fetch
models from third-party hosts. Weights, DLLs and generated WASM remain excluded from git.
It prefers DirectML, observes actual kernel EPs in a synthetic warmup, and rejects
CPU-only fallback. Some graph operations may execute on CPU. Detection seeds one
ROI, repeated on low confidence/loss and every 30 tracked frames. Redetection
requires overlap with the selected person; ambiguous scenes produce no poses.
Restart capture to reset selection.

For other models, copy a template, pin its weight SHA-256, verify tensors and review
weight/data terms separately. `TO_BE_PINNED` templates cannot load. Set
`--ort-dylib <dll>` and `--model-manifest <json>`, and place a compatible `person-detector.json` beside
the pose manifest or use the installed detector. Single-file ONNX only; binaries
are never committed.

`manifest.schema.json` and the Rust loader validate metadata. Float32 NCHW pixels
use `(value_0_to_255 - mean) / std`. Old manifests default to `roi_affine`, centered
padding, zero pad value and divisor 1. Letterbox uses rounded keep-ratio resize,
`pad_anchor` (`top_left` or `center`), `pad_value`, `pad_to_square` and static dimensions
already divisible by `size_divisor`. Its affine maps boxes back to source pixels.
The pinned detector uses BGR 416x416, bottom/right padding 114 and divisor 32.
Pose uses RGB 192x256, export normalization and top-down affine padding 1.25.

Supported outputs: float32 SimCC `[1,K,X]`/`[1,K,Y]`, heatmaps `[1,K,H,W]`, or float32
`dets [1,N,5]` (input-pixel xyxy+score) with int64 `labels [1,N]`. Graph output order
is used unless `ModelPaths.output_names` overrides it. The 133-keypoint pose supplies body/feet plus 51 additive detail points (42 hand and
9 face points); old manifests omit `detail_mapping` without changing body behavior. NV12/YUY2 assume BT.601 limited range
and shared NV12 plane stride; MJPEG is unsupported. Real-scene accuracy is unverified.

Inspect metadata and actual synthetic output shapes with `inspect_model DLL MODEL...`.
The ignored `directml_usb_pipeline_smoke` test uses `MOCAP_USB_DATA_DIR` (an absolute
installed data directory), and prints actual EPs and timings for synthetic detector
and explicit-ROI pose runs. Use Cargo `--offline` and a dedicated target directory.
Synthetic smoke results do not establish camera accuracy.

## Optional hand refinement

The pinned hand graph is RTMPose-m hand5, archive 51,270,352 bytes and ONNX
55,080,248 bytes. [artifacts.json](artifacts.json) pins both hashes and the exact
HTTPS URL (no redirects). The archive's real ONNX input is float32
[batch,3,256,256], with dynamic batch and 512-bin SimCC x/y outputs. Its
pipeline.json preprocessing claims 192x256; the graph and decoder instead use
256x256. The loader reads session input metadata and rejects disagreement with
the manifest. RGB mean [123.675,116.28,103.53] and std [58.395,57.12,57.375]
match the bundled pipeline normalization.

RTMW blocks 91..111 / 112..132 are the person's anatomical left/right hand,
respectively, in the same wrist/thumb/index/middle/ring/little order as the detail
contract. Selected iBUG face indices map as follows (add 23 for RTMW index):
left eye inner/outer 42/45, right eye inner/outer 39/36, mouth left/right 54/48,
nose bridge/tip 27/30, chin 8. This follows the
[upstream COCO-WholeBody definition](https://github.com/open-mmlab/mmpose/blob/main/configs/_base_/datasets/coco_wholebody.py).
Left/right names never change with display mirroring.

A confident wrist is required. Confident RTMW hand points define a square crop;
otherwise elbow-to-wrist direction seeds a square of 0.9 times forearm length.
Shared affine padding is 1.25, with smoothed crops and conservative size limits.
Both hands use one run when the graph has dynamic batch, otherwise separate runs.
Refinement replaces one hand only when its mean score improves, with missing
points counted as zero. Raw scores across models are a heuristic, not calibrated
probabilities. Missing assets, shape errors, or CPU-only fallback disable only
refinement. Restart camera capture after installing missing hand assets.

Desktop enables refinement by default through
RtmPoseEstimator::new_with_hand(config, paths, hand_refine). The boolean exposes
a future config switch without changing the fixed estimator trait or desktop
config contract. Setup hand_refine reports asset availability; camera start returns
the actual session state. Body readiness remains independent of optional acquisition.
Real camera/GPU accuracy, latency, thermal load, and finger occlusions are unverified.
