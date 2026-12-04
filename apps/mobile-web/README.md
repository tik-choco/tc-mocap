# Phone pose camera

Phone-first Japanese PWA, hosted on a public static HTTPS site at any sub-path.
The desktop admin UI stays on loopback. This app has no desktop HTTP pairing,
LAN WebSocket, CA download, or certificate fingerprint flow.

An invite is `#v=2&s=…&p=…&k=…&t=…&e=…`. The fragment is removed synchronously
before storage, worker creation, service-worker registration, or network activity.
The device uses a non-extractable ECDSA P-256 key in IndexedDB. Compare the large
six-digit SAS with the desktop and approve there. Only after authenticated approval
does the app save the public-key pin, private signaling secret and resume route; invite tokens are never
stored. Later visits resume automatically. “端末を忘れる” deletes both the key and
resume record. Revoke the device on the desktop as well.

## Transport and privacy

Pinned `@tik-choco/mistlib` 0.8.0-beta.6 and its wasm are bundled locally. The config
explicitly sets `iceServers: []`, zero overlay hops and zero storage capacity;
`get_config()` verifies the critical settings before joining the room. The app
never calls mistlib storage or media-track APIs, and always unicasts to the invite's
PC peer ID. Other senders are discarded before the link. Room membership is not
authentication. The `src/link/` v2 handshake checks signatures, the PC key pin,
single-use token and SAS approval. Approved application payloads are raw protobuf
inside WebRTC DTLS, with no additional ECDH or AEAD record layer. Pose observations
use Unreliable delivery with a latest-wins slot before transmission. Control and board
corners use Reliable delivery. Reconnect uses bounded exponential backoff and a
fresh authenticated link. Expired accepted links also reconnect through backoff.
Failure never selects another transport.

Nostr signaling uses a private per-PC PSK derived from the QR secret (salt
`tc-mocap-v2`, kinds 25049/25050, TTL 600). The app fetches the relay list from
`https://data.tik-choco.com/server/relays.json` and tries loopback relays first.
The content security policy allows secure WebSockets and plain WebSockets on
loopback. SDP/ICE and DTLS fingerprints are encrypted and authenticated with the PSK;
relays still observe timing, size and routing metadata. Application payloads go
through LAN WebRTC DTLS. Revocation rotates the secret: connected approved devices
receive the new secret, while offline devices need a new QR. A current secret
holder controlling a relay can attack other devices' DTLS connections. The static
host serves the app and model. No audio, recording, analytics, crash upload, CDN,
public STUN/TURN or application-data relay is used. The MediaPipe telemetry
neutralizer fails the build when the pinned upstream code shape changes.

The privacy audit pins the exact vendor wasm hash and allows its three unused
default STUN strings only inside that binary. The runtime ICE override and readback
are separately checked and tested. A dependency update requires re-review.
Static audits and mocked tests do not establish real network privacy.

## On-device board calibration

Start the camera explicitly. An authenticated `CalibrationControl` for the exact
active camera index/epoch switches the frame scheduler to a ChArUco Worker.
`charuco.wasm` uses the raw ABI v1 described in `crates/charuco/README.md` and
`WebAssembly.instantiate`; no OpenCV.js or remote loader is required. Only
DICT_4X4_50 boards are supported. Frames remain in the worker; only copied corner
IDs and pixel-centre coordinates leave detection. Observations include board ID,
camera epoch and device-clock frame timestamp. Detection runs at the lower of
the requested maximum rate and 5 Hz. ABI marker search internally downscales,
while refinement uses the original image. Bounded-search errors discard results.

Pose inference pauses during calibration. Feedback shows Japanese stage, coverage
percentage and guidance. Disable, disconnect, stop, or camera geometry changes
terminate calibration and suppress late results. Stop releases all camera tracks.
Visibility loss also stops capture. Wake Lock is requested when available.

## Build and deploy

Use Node 24 and the Rust toolchain/wasm32 target in the root toolchain file.

```sh
npm ci
node scripts/fetch-pose-model.mjs
node scripts/fetch-hand-model.mjs
npm run typecheck
npm test
npm run build
node ../../scripts/privacy-audit.mjs
```

Offline model provisioning:

```sh
node scripts/fetch-pose-model.mjs --from ../../target/downloads/pose_landmarker_lite.task
node scripts/fetch-hand-model.mjs --from ../../target/downloads/hand_landmarker.task
```

The build-time downloader pins the official MediaPipe lite model and SHA-256
`59929e1d1ee95287735ddd833b19cf4ac46d29bc7afddbbf6753c459690d574a`.
The runtime never downloads third-party model files; the deployed site serves
`models/pose_landmarker_lite.task`. The build also verifies the model hash.
The optional hand model is served at `models/hand_landmarker.task` (7,819,105 bytes,
SHA-256 `fbc2a30080c3c557093b5ddfc334698132eb341044ccee322ccf8bcf3607cde1`).
Both models must be provisioned before building, including in deployment jobs.
Generated model/wasm assets belong in deployment output, not source control.
`prebuild` builds the ChArUco crate offline in `target/charuco-wasm` and copies the wasm.
Tests mock wasm and camera access and do not require generated assets.

Vite base, manifest start URL/scope, asset URLs, and service-worker registration
are relative. The service worker caches only static site assets, bypasses the
relay-list request, and never caches keys, observations or invite data. Updates
activate after pages close rather than taking over a running capture.

`.github/workflows/pages.yml` builds on main or manual dispatch and deploys dist
using Pages OIDC without repository secrets. Action version tags are used because
full commit SHAs were not verified offline; pin reviewed SHAs before publication.

Real phones, Nostr relays, LAN WebRTC, camera behavior, battery/thermal performance
and Pages deployment remain **unverified**. mistlib's JS ABI does not report receive
delivery mode or expose data-channel buffered amount; the link's authenticated
channel byte selects delivery, and app queues are bounded, but engine buffers need
hardware/network audit. The wasm API has room leave but no complete runtime
shutdown API. Desktop ingest must accept a fresh authenticated Hello session ID
and compare subsequent Pose frames against it; the link does not assign a session
ID. CalibrationObservation currently has no timestamp-kind/uncertainty fields.

## Phone guidance

The three steps show QR setup, six-digit comparison and explicit camera start.
The primary action becomes Stop during capture, preparation and calibration;
Stop releases camera tracks. Key deletion requires confirmation inside Details.
Connection, camera settings and privacy notes are also in Details.

The local canvas skeleton receives copied, non-mirrored image-space joints after
`mapJoints`. Only a mirrored preview mirrors the overlay. It is never sent,
stored or logged; stop, calibration and 1.5 seconds without results clear it.
Framing uses score >= 0.5 and a 2% image-edge margin. Full-body guidance requires
both shoulders, wrists, hips, ankles, heels and foot tips. Head details do not
affect this display heuristic; it is not an accuracy measure. Phone and camera
visual behavior remain unverified.

Pose also supplies seven face points (eye corners, mouth corners and nose tip)
and approximate wrist/index/pinky palm points at half score in `Pose2DFrame.details`.
No nose bridge, chin or pose thumb approximation is sent. Body joints are unchanged.
“指も送る（近くで撮影向け）” in Details opts into a second local HandLandmarker,
off by default and saved as a boolean control. It is created lazily in the inference
Worker, in VIDEO mode with at most two hands. Worker transfer fallback continues
body and face inference without fingers and reports that fingers are unavailable.
Hand initialization or detection failure also leaves body capture running; toggle
off/on to retry the optional model.

Full hand detections replace the approximate palm points for their matched side.
Assignment uses the nearest confident anatomical pose wrist in unmirrored pixel
coordinates, within 1.5 palm sizes; ambiguous wrists are rejected. Selfie handedness
labels are ignored. Over-budget hand inference runs every Nth frame; cached hands
are omitted at 100 ms, and geometry/control changes invalidate them. Full hand
scores use the matched pose wrist score (hand points have no per-point visibility).
The local hand overlay follows display mirroring only. Neither images nor z/world
landmarks leave the Worker. Both tasks use the same telemetry-disabled package and
same-origin assets; the service worker caches the two pinned static models.
Real phone finger accuracy, speed and thermal behavior remain **unverified**.
