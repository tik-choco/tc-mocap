# mocap-charuco

Dependency-free grayscale ChArUco detection, native and `wasm32-unknown-unknown`.
Only `DICT_4X4_50` and OpenCV's default non-legacy board are supported. Marker
IDs are assigned row-major to white squares (`(x+y)%2 == 1`). Corner ID is
`(y-1)*(squares_x-1)+(x-1)`, with board coordinates `(x*square_len,y*square_len)`.
The fixture generator verifies these conventions against OpenCV 4.12, including
boards with an even number of rows.

`GrayImage::new(width,height,stride,bytes)` validates grayscale input.
`from_nv12` borrows the Y plane; `from_yuy2` borrows packed luma with a two-byte
pixel step. `RgbaGray::new` converts canvas RGBA locally. `detect(image,board,config)`
returns sorted corners and numeric marker statistics. Images are never logged,
stored, or transmitted by this crate.

Search uses four adaptive threshold windows, connected border extraction, convex
quad approximation, projective cell sampling, Otsu thresholding, a black border
check and rotation-aware dictionary matching. Ambiguous duplicated marker IDs
are removed. Two adjacent markers must support each local homography estimate;
inconsistent estimates reject the board. Gaussian gradient refinement runs on
the original image. Marker search defaults to a maximum dimension of 960, with
bounded candidate/component counts. `work_limit_reached` means the result is
incomplete: callers must discard it. Input is limited to 8192 per dimension and
16,777,216 pixels; configuration cannot exceed a search dimension of 2048.

## Coordinate compatibility

Outputs use the **pixel-centre convention** shared by the whole project (`specs/conventions.md`):
the centre of the top-left pixel is (0, 0), as returned by `cornerSubPix`. OpenCV 4.12
`CharucoDetector` adds an explicit `+0.5` after `cornerSubPix`
([implementation](https://github.com/opencv/opencv/blob/4.12.0/modules/objdetect/src/aruco/charuco_detector.cpp)),
so its corners are 0.5 px right/down of ours; the OpenCV cross-check test accounts for that.
Profiles produced by the Python developer tool from `CharucoDetector` output carry that +0.5 bias.

## WebAssembly ABI, version 1

Build offline with `node apps/mobile-web/scripts/build-charuco-wasm.mjs`.
It builds in `target/charuco-wasm` and copies the generated asset to
`apps/mobile-web/public/charuco.wasm`. This generated file is gitignored.
No wasm-bindgen, imports, glue package, or network fetch is required.

| Export | Contract |
| --- | --- |
| `memory` | WebAssembly linear memory |
| `charuco_version() -> u32` | Returns `1` |
| `charuco_alloc(len: u32) -> u32` | Zero-filled allocation; `0` on invalid length/limit |
| `charuco_free(ptr: u32, len: u32)` | Free using exact original length; invalid/double free is ignored |
| `charuco_detect_rgba(ptr, width, height, squares_x, squares_y: u32, square_len, marker_len: f32) -> i32` | Packed RGBA at an allocated pointer; returns corner count or error |
| `charuco_result_ptr() -> u32` | Pointer to `count * 3` float32 values, or `0` for empty/error result |

Result triples are `[id,u,v]`; IDs are exactly representable float32 integers.
The result is owned by Rust and valid until the next detection. Copy it before
calling again. Never free the result pointer. Calls are synchronous, per wasm
instance; use one instance in a Web Worker. Recreate typed array views after
every allocating/detection call because memory can grow. Up to four input
allocations with a combined 64 MiB are permitted. Unknown pointers are rejected
using an allocation registry; they are never dereferenced.

Errors: `-1` invalid image/pointer, `-2` invalid board, `-3` invalid configuration,
`-4` bounded search exhausted. Error calls clear the previous result.

```js
const { instance } = await WebAssembly.instantiate(wasmBytes, {});
const e = instance.exports;
if (e.charuco_version() !== 1) throw new Error('Unsupported detector ABI');
const len = imageData.data.length;
const ptr = e.charuco_alloc(len);
if (!ptr) throw new Error('Detector allocation failed');
try {
  new Uint8Array(e.memory.buffer, ptr, len).set(imageData.data);
  const count = e.charuco_detect_rgba(ptr, imageData.width, imageData.height,
    7, 5, 0.04, 0.03);
  if (count < 0) throw new Error(`Detector error ${count}`);
  const corners = count ? new Float32Array(e.memory.buffer,
    e.charuco_result_ptr(), count * 3).slice() : new Float32Array();
  // Send only corners through the authenticated application protocol.
} finally {
  e.charuco_free(ptr, len);
}
```

## Verification and limits

`cargo test -p mocap-charuco --offline` exercises
the independent renderer, rotations, perspective, blur/noise, occlusion, small
markers, image edges, layouts, negative images and four OpenCV fixtures.
Run the timing test with `cargo test -p mocap-charuco --release --offline
timing_720p -- --ignored --nocapture`.
`node crates/charuco/tests/wasm-smoke.mjs` checks the built ABI and fixtures.
Regenerate fixtures/dictionary with the existing developer Python environment
and `tools/calibration/gen_charuco_fixtures.py` (OpenCV 4.12).

Fixtures are synthetic; real camera robustness, phone performance, printing
quality, strong lens distortion and illumination extremes remain unverified.
Severe blur, clipped markers and work limits fail closed. Distinct physical
boards reusing the same marker IDs are not supported. A larger board sharing
the same IDs/layout as a smaller visible crop cannot be distinguished from that
crop using corners alone (for example 7x5 visible inside a claimed 7x6 board).
Callers must bind the chosen board dimensions to the user's printed board.
