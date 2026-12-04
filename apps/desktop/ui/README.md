# Guided admin setup

Japanese UI for the loopback desktop listener. The default skeleton view has no runtime dependencies. Serve this directory
at `/` with JavaScript MIME types; no build or package installation is needed.
The first screen shows one status and action, camera name/dot chips, the persistent
3D/VRM surface, and VMC/VRChat toggles with emergency stop. Camera readings are in
tooltips and details. A missing hand model exposes a manual fetch even when automatic
downloads are off. The closed settings disclosure contains three hash-routed steps
implementing `specs/admin-api.md` v2: cameras and SAS pairing, board-less VR calibration,
and tracking. The collapsed optional board
section preserves printing, intrinsic-only or floor calibration, and contact or
automatic VR alignment. Emergency stop and results remain reachable on every step.
Phone connections use public Nostr relays for signaling metadata; application
payloads stay on the local devices and PC. Poses handed to VRChat are subject to
VRChat's networking.

Status and pairing state refresh every second while visible. Requests use the
admin header, same-origin credentials, no-store, no redirects, and a five-second
timeout (60 seconds for VRM binary transfers). Server strings are rendered as text. QR and board SVGs use guarded fetches
and revocable blob URLs; invitation URLs are never displayed or persisted. Use the
CSP in `index.html` unchanged. No admin service worker is installed.

The next-action panel uses a short sentence. Full guidance, completion badges,
camera capture, tracker quality, observation age and placement advice are in settings.
Preview controls, VRM import, source chips, numbers and 2D detections are in one
closed details disclosure. The footer privacy disclosure contains asset downloads,
unverified limits and the reminder to stop phone capture on each phone. Tests render
mocked states against the HTML and enforce a 250-character first-screen budget,
excluding camera names and the contents of closed disclosures and hidden elements.
Contact points and hand counts restore from server progress after reloading;
older servers use a temporary local list. Confirmed USB modes come from start
responses and are unknown after reloading. Path labels never assume a direct link.
VR calibration uses one primary action for collection, off-thread calculation and
passed-only result acceptance. Per-camera movement instructions, safe failure
reasons and confidence limitations remain visible. Single-camera and two-camera
results explicitly show low confidence. Floor and VR-space confirmation gate
completion and output; persistent space changes prompt recalibration. Manual and
saved-board floor overrides are available. Real-hardware accuracy is unverified.
Automatic alignment is experimental. VRChat Calibrate FBT remains a separate step.
The SteamVR card in the tracking step uses `status.steamvr` and the guarded mode,
registration and removal requests. The selected VR input changes the calibration
instructions. Driver echo error and VRChat guidance are in the card's disclosure.
Layouts support narrow screens and system dark mode. Synthetic headless-browser
preview checks cover the calibrated light view and uncalibrated dark view,
including landscape/portrait 2D canvases. Hardware flows and physical printing
remain unverified; tests mock the API.

The persistent `#preview` surface displays camera-only 2D detections in details before
calibration, and a perspective 3D skeleton after calibration. `view3d.js` contains
pure geometry, quality styling and summary helpers; `preview.js` owns canvas
rendering and interactions. Both modules are embedded and served at
`/view3d.js` and `/preview.js` with a JavaScript MIME type by the desktop listener,
alongside `/app.js`, `/copy.js` and `/format.js`. A backend without the preview
endpoint shows a short unsupported message on HTTP 404.

UI copy for Japanese, English and Simplified Chinese lives in `copy.js`.
`test/i18n.test.mjs` fails if a language is missing a key (nested keys
included) or has an empty string, so add every new string in all three
languages.

The preview also accepts one local `.vrm` file, up to 128 MiB. The file is stored
only on this PC through guarded binary `PUT /api/admin/avatar`, restored using
`GET /api/admin/avatar/info` and `GET /api/admin/avatar`, and removed with a
confirmed `DELETE /api/admin/avatar`. It is never sent to phones or VRChat.
Metadata and errors are rendered as text; an older backend shows an unsupported
message. Skeleton remains the default. `/avatar.js`, `/retarget.js` and
`/vendor/vrm-runtime.js` must be embedded as JavaScript assets. The local runtime
bundle is imported only when the user opens VRM mode; its reproducible source and
licenses are in `tools/ui-vendor`. Static checks pin the reviewed bundle digest.
There is no CDN or import map. Embedded GLB resources are checked before parsing;
external image/buffer references are refused by both preflight and loader.

`retarget.js` is a pure, DOM-free, library-free solver. `avatar.js` gathers the
normalized rig rest positions/rotations once after VRM0 correction and a fixed
180-degree facing yaw. Anatomical left drives left. Torso frames and hinge planes
drive normalized local rotations, with quality-gated hip/foot trackers and clamped
head aim. Missing evidence may be held or inferred, or fall back to an idle pose;
the default-on fill control can be turned off to inspect raw capture. The six
body-part chips show the least certain source in each region, or unknown if the
source cannot be determined. Predicted and monocular inputs are shown conservatively
as interpolation. The waiting notice appears for stale or untracked data.
Hip translation uses a rolling median of observed leg length and a low ankle
clearance estimate relative to the floor; it is approximate, without foot IK.
Spring bones use the VRM runtime update. Faces and fingers are not tracked.
VRM mode works with calibrated preview worlds and synthetic demo input without VR.
The UI also accepts `body_floor` preview worlds for body-based calibration.
The `vr` world was checked in a synthetic demo, and `body_floor` in synthetic tests.
The optional faint skeleton remains in subject metres and excludes lost joints;
differently sized avatars will not match it point for point. Mirror changes only
the displayed canvas. VRM framing uses the loaded avatar bounds, and front, side,
top and reset buttons control the orbit. Optional hip follow moves the camera and
target together; the floor grid and contact shadow are visual aids.

VRM rendering shares the preview animation loop and pauses while hidden. Leaving
the screen, selecting Skeleton, replacing or deleting the file releases rig
geometry, materials, textures, orbit controls and WebGL resources. An import,
WebGL or loading failure keeps the skeleton view available. Motion is not saved.
Synthetic tests cover T-pose, arms down, knee/elbow bend planes, right turns,
left/right correspondence, missing points, floor scaling, smoothing and corrected
VRM0/VRM1 rest rigs. Earlier local headless-browser checks exercised both VRM versions
with frozen synthetic demo poses, right turns, mirroring, hidden-page pause and
view disposal, without changing CSP. The VRM framing, controls and shadow have
scene-and-renderer-stub tests; their real-browser rendering remains unverified.
Real avatars with unusual proportions, physical capture, foot contact,
spring-bone stability and real-hardware accuracy remain unverified.

Preview requests use `GET /api/admin/preview` with the existing admin guard,
at most once per 120 ms, only on the visible preview screen. Leaving the screen
or hiding the document aborts requests, ignores late responses and cancels
animation. No poses are persisted, recorded or logged by the preview.
The world frame is metres, right-handed, Y up; camera quaternions are
camera-to-world, with optical Z forward and Y down. VR markers are overlaid
only in VR world. Unknown quality, nonfinite coordinates and missing joints
are hidden. Prediction and monocular completion use separate marker shapes
and dashed bones. The grid spacing is 1 m; this display does not certify accuracy.

Orbit by dragging, zoom with the wheel or a pinch, and pan with Shift/right drag
or two fingers. The focused canvas accepts arrows, plus/minus and Home. Buttons
select front/side/top/reset; optional hip follow keeps the current hip centred.
The demo banner is driven by `status.demo`; its calibration action uses
`POST /api/admin/demo/calibrate`. The ordinary VR calibration flow is retained.

Synthetic browser checks use the loopback fixture server (no hardware or OSC):

```sh
node apps/desktop/ui/test/preview-mock.mjs 17643 board_floor
```

The last argument also accepts `none`, `vr`, `empty`, `stale`, `partial` or `unsupported`.
Open loopback port 17643 at `/#preview`; capture with a headless browser if needed.
Real cameras, VR input, touch devices and hardware accuracy remain unverified.

Run from the repository root:

```sh
node --test "apps/desktop/ui/test/*.test.mjs"
node apps/desktop/ui/verify-static.mjs
```
