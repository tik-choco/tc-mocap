# tc-mocap

[日本語 README](README.ja.md) · [简体中文 README](README.zh.md)

## Choose how to get started

- **Browser sample.** [Try the motion sample in your browser](https://tik-choco.github.io/tc-mocap/). No camera, Rust installation, or repository checkout is needed.
- **Windows app.** [Download the desktop app](#download-the-windows-app). No Rust installation or repository checkout is needed.
- **Local demo.** Follow the [local demo steps](#run-the-local-demo) with a repository checkout and the Rust toolchain pinned in `rust-toolchain.toml`. Internet access is needed to fetch dependencies if they aren't cached. No camera, headset, or external receiver is needed.
- **Real-camera tracking.** See [Getting started](#getting-started) for setup with a USB camera or phone and the pinned Rust toolchain. The initial target is Quest 3 with VRChat on Windows 11 x64. This setup is experimental and real-hardware acceptance is unverified.

### Download the Windows app

1. Download `tc-mocap-v<version>-windows-x64.zip` from [GitHub Releases](https://github.com/tik-choco/tc-mocap/releases) and extract the whole archive.
2. Run `tc-mocap.exe`. The setup page opens in your browser on the first run. On later runs, open the
   local URL printed after `Admin:` or start the app with `--open`. Keep the console window open while using the app.
3. Continue with [adding a camera](#getting-started). To try it without a camera, run `.\tc-mocap.exe --demo --open`.

The app targets Windows 11 x64. It is not code-signed, so Windows may show a SmartScreen warning;
`SHA256SUMS.txt` on the release page has the checksum. USB camera models and runtimes are not in the
archive; the app downloads them on first run ([terms](models/README.md)). They may also need the
Microsoft Visual C++ Redistributable (x64).

### Run the local demo

Install the Rust toolchain specified in `rust-toolchain.toml` and run the commands below from the repository root.

**Missing dependencies:** With internet access, run this once to cache the locked Cargo dependencies.

```sh
cargo fetch --locked
```

**Dependencies already cached:** Skip the fetch. Once the cache is ready, launch the demo offline:

```sh
cargo demo
```

The setup page opens in your browser. Select **Start motion preview** to see the synthetic skeleton
move. If the page does not open automatically, use the local URL printed after `Admin:`.
No camera, headset, or external receiver is needed.

To track with your own camera, exit the demo and follow [Getting started](#getting-started) to add
and calibrate your camera. Choose **VRChat OSC** for VRChat or **VMC** for a VMC-compatible receiver.

## Overview

Camera full-body tracking for VR, initially targeting Quest 3 + VRChat on Windows 11 x64.
USB cameras and phone browsers estimate body keypoints; the PC combines them into hip and foot
trackers and sends them to VRChat over OSC.

> **Status: experimental; real-hardware acceptance is unverified.**
> Automated tests use synthetic data and local or mocked peers. Real cameras, phones, public
> Nostr relays, LAN WebRTC, GPU performance with VRChat, Quest and VRChat compatibility need
> testing. Synthetic results are not accuracy or latency claims.

## Output

Use VRChat OSC with VR, or enable VMC in the tracking step to send without VR; both may run together.
VMC defaults to `127.0.0.1:39539`, also works in `--demo`, and sends partial/inferred bones.
Unseen body parts are omitted by default. Enable **Return unseen body parts to an upright pose**
(**見えない部位を直立に戻す**) to start returning them to that pose after 2 seconds.
Private LAN targets need approval on each launch. Use normalized T-pose retargeting on the receiver;
actual receiver interoperability is unverified. See [VMC compatibility](crates/vmc-out/README.md).

### SteamVR mode (experimental)

Build both packages so `driver_tc_mocap.dll` is next to `tc-mocap.exe` in the release directory.

```powershell
cargo build -p mocap-desktop -p mocap-steamvr-driver --release --locked
```

In **Settings → Tracking → SteamVR** (**設定 → 追跡 → SteamVR**), enable **Use with SteamVR (experimental)**
(**SteamVRで使う（実験的）**), click **Register driver** (**ドライバーを登録**), then restart SteamVR.
Calibrate with the HMD and both controllers. This mode disables VRChat OSC tracker output.
Hardware operation is unverified. [SteamVR specification](specs/steamvr.md)

## Getting started

Requirements: Windows 11 x64 and Rust pinned by `rust-toolchain.toml`. Node.js 24+ is needed
for PWA development and the optional offline installer.
Start with fixed cameras, one person and a clear, well-lit floor area. The phone and PC must be on
the same LAN. The public PWA and Nostr signaling require internet access.

From the repository root, review the [model and runtime terms](models/README.md), then run:

```powershell
cargo build -p mocap-desktop --release --locked --offline --target-dir target/build
.\target\build\release\tc-mocap.exe --open
```

With `just` installed, you can also use `just release` to build the desktop app or
`just run-release` to build and start it. `just build` and `just run` use the debug
profile. App flags follow the recipe name, for example `just run-release --no-open`.
Arguments are interpreted by the recipe shell; preserve inner quotes around paths
containing spaces, for example `just run --data-dir "'target/local data'" --print-config` in PowerShell.
These recipes use Cargo's default output directory (`target`, unless
`CARGO_TARGET_DIR` is set). Set `CARGO_NET_OFFLINE=true` to build without fetching dependencies.

At startup, the app verifies pinned sizes and SHA-256 hashes in the background and downloads
missing or damaged USB models and runtimes. No manual model step or acceptance click is required. The admin UI
shows download progress and offers retry after failure. Downloads run separately from capture and
OSC output. Add `--no-download` to disable network acquisition; existing installed assets still work.
This saves `auto_download_models: false`; set it back to `true` in `config.json` to enable acquisition again.
For prepared offline archives, run `node scripts/install-usb-models.mjs --from <archive-dir>`.
Assets and settings default to `%LOCALAPPDATA%\tc-mocap`; use `--data-dir <dir>` on the installer
and app to change that location. `tc-mocap --print-config` displays settings; `--no-open` disables
opening the browser. Rust dependencies must already be fetched for the offline build.

Open the printed admin URL (default `http://127.0.0.1:8787/`) on the PC. The UI is in Japanese:

1. **カメラを追加:** refresh the USB list, select a supported mode and start capture. For a phone,
   choose **招待を開く・QRを表示**, scan the QR, compare the six-digit SAS on both screens and
   approve on the PC. Start the phone camera explicitly and keep the page visible. Invites last
   120 seconds and are single-use.
2. **VRで校正:** no printing is required. Enable OSC in VRChat and **Allow Sending Head and
   Wrist VR Tracking OSC Data**, then check head/wrist freshness. Wear VR and start calibration
   for the active cameras together. Follow the hints: move your hands across the view, change
   distance safely, turn your wrists and keep both ears visible. Finish collection, wait for
   the calculation, review the result and accept only a passing result. Cameras are calibrated
   directly into VR space; a separate board-to-VR alignment is unnecessary. This experimental
   method and its thresholds are unverified on hardware. One-camera results have low confidence;
   two-camera results lack held-out-camera validation. At least two cameras are needed for
   the VR-space and floor checks that permit OSC output.
3. **トラッキング:** stand still with both feet visible in at least two cameras until the floor
   and VR-space checks are ready. If automatic floor detection fails, enter the measured floor
   height in VR coordinates; this does not bypass the VR-space check. Check camera, clock,
   tracker and OSC status, then enable output if stopped. Perform VRChat's **Calibrate FBT**
   separately. Recalibrate after moving cameras or recentering/changing the playspace. Restored
   profiles wait for a fresh VR-space check before output. **緊急停止** stops PC capture and OSC;
   stop phone cameras on each phone as well.

**精度を上げる（任意）: ボードを使う** contains the optional ChArUco workflow. Save the board
definition, print the SVG at 100%, measure its square/marker lengths and mount it flat. Accepted
intrinsics can improve a later VR calibration when the camera configuration matches. The existing
floor-board calibration and contact VR alignment remain available as a separate workflow. Their
board-world profiles cannot be fused with VR-world profiles. No accuracy improvement is established
on real hardware; see the [test procedures](specs/hardware-test-procedures.md#h07).

The default phone URL is `https://tik-choco.github.io/tc-mocap/`; deployment and availability are
unverified. Set `--pwa-url <https-url>` to your deployed static PWA before opening an invite.
[PWA build instructions](apps/mobile-web/README.md#build-and-deploy) cover bundled model/WASM
assets. Detailed tests are in [hardware-test-procedures.md](specs/hardware-test-procedures.md).

## Privacy model

- Phone communication uses **mistlib WebRTC data channels only**, with `iceServers: []` and no
  STUN/TURN or application-data relay fallback. The PC admin UI/API is on `127.0.0.1` only; the
  PWA is served by a public static HTTPS host.
- Public Nostr relays and relay-list retrieval are permitted for signaling only. A private
  per-PC secret protects signaling, including SDP/DTLS fingerprints; WebRTC DTLS protects
  application bytes. `mocap-link` v2 checks pinned signing keys, single-use invitations and SAS
  approval. Relays can still observe timing, sizes and routing metadata. Keep invite QR codes
  private: a holder of the current secret who controls a relay can attack other connections.
  Revoking a device rotates the secret; offline devices need a new QR.
- Default phone mode is `keypoints_only`: video stays on the phone. Selected body joints (no
  face points), timestamps, quality and calibration corners go to the paired PC. No audio,
  default recording, analytics or crash upload. Model/WASM assets are bundled with the PWA;
  there is no third-party runtime model download.
- Desktop asset acquisition contacts only `www.nuget.org`, `globalcdn.nuget.org` and
  `download.openmmlab.com`, for the exact HTTPS files in [models/artifacts.json](models/artifacts.json).
  Redirects are pinned per artifact. These requests acquire files and upload no observations or
  telemetry. `--no-download` disables this acquisition; it does not disable PWA or Nostr signaling.
- The intended data boundary is the LAN: video, keypoints and calibration payloads never go to
  public signaling services. Final tracker poses drive the avatar and are transmitted by VRChat
  through its own networking. OS, browser and VRChat traffic are separate from tc-mocap traffic.
- **The LAN boundary is unverified on real networks.** Empty ICE servers limit discovery to host
  candidates but do not prove the selected path stays on a private LAN, especially with public
  IPv6, VPNs or multiple interfaces. mistlib routing/storage controls have unresolved limits:
  see [ADR 0008](specs/decisions/0008-mistlib-only-transport.md).
  Connection failure is surfaced without switching transports.

`node scripts/privacy-audit.mjs` checks sources and build output. The PWA build disables
MediaPipe telemetry and fails if the expected vendor code changes. Static checks and CSP are
guards; packet capture is required to establish actual network behavior.

## Layout

| Path | Purpose |
|---|---|
| `crates/core`, `crates/protocol` | Shared contracts, conventions and bounded protobuf messages |
| `crates/capture`, `crates/capture-mf` | Windows camera capture |
| `crates/inference`, `crates/inference-ort` | Models and dynamically loaded ONNX Runtime |
| `crates/transport`, `crates/transport-mistlib`, `crates/link` | PSK-authenticated mistlib signaling, DTLS and signed pairing |
| `crates/local-server` | Guarded loopback admin HTTP server |
| `crates/charuco`, `crates/calibration` | Board detection, intrinsic/extrinsic calibration, VR alignment |
| `crates/time-sync`, `crates/body-fusion`, `crates/camera-registry` | Clock mapping, fusion, lifecycle |
| `crates/privacy-policy`, `crates/diagnostics`, `crates/vrchat-bridge` | Privacy policy, numeric metrics, OSC/OSCQuery |
| `crates/synthetic-input`, `crates/eval` | Synthetic motion, faults and evaluation |
| `apps/desktop`, `apps/desktop/ui`, `apps/mobile-web` | Desktop app, admin UI, phone PWA |
| `tools/calibration`, `models`, `specs` | Developer cross-checks, model policy, specifications |

## Development checks

With npm dependencies, Rust dependencies and the PWA model already provisioned:

```powershell
cargo fmt --all -- --check
cargo clippy --workspace --all-targets --locked --offline --target-dir target/build -- -D warnings
cargo test --workspace --locked --offline --target-dir target/build
$env:CARGO_TARGET_DIR='target/build'
npm --prefix apps/mobile-web run typecheck
npm --prefix apps/mobile-web test
npm --prefix apps/mobile-web run build
node --test "apps/desktop/ui/test/*.test.mjs"
node apps/desktop/ui/verify-static.mjs
node --test scripts/test
node scripts/link-interop.mjs
node scripts/privacy-audit.mjs
```

## Releasing the desktop app

[release.yml](.github/workflows/release.yml) tests and builds the Windows package on every push to
`develop` and keeps the zip as a workflow artifact. To publish a release, set `version` under
`[workspace.package]` in `Cargo.toml`, run `cargo update --workspace` to update `Cargo.lock`, merge
to `main`, then push the matching tag:

```sh
git fetch origin
git tag v0.1.0 origin/main
git push origin v0.1.0
```

The workflow stops if the tag and version differ. A suffix such as `v0.2.0-beta.1` publishes a prerelease.

## Known limitations

`lan_video` and native mobile apps are unavailable. Single-camera tracking is a lower-accuracy
fallback; automatic VR alignment is experimental. Model training-data terms and weight
redistribution remain unverified. Real hardware, public hosting, packet audits and long runs
are pending; see [acceptance tests](specs/ACCEPTANCE.md).

## License

Repository code uses MPL-2.0 (see `LICENSE`).
Models and third-party runtimes have separate terms. Review [models/README.md](models/README.md)
and [dependency-lock.md](specs/p0/dependency-lock.md) before use or distribution.

### VRなしで試す（実験的）

2〜4台の固定カメラを開始し、校正方法から「VRなしで校正（身長を入力）」を選びます。
身長をcmで入力し、すべてのカメラに両耳から足先まで映して3秒まっすぐ立ち、その後20〜30秒歩いて腕を回してください。
検証に合格した結果を採用すると、VRなしで3Dプレビューや自分のVRMを確認できます。
不合格時は表示された理由を直してやり直してください。単眼は対応しません。
入力身長と身体比率による尺度・床・実寸精度は実機未検証です。2台はカメラ間の整合性だけの低信頼モードです。
VRChatへの送信には、後からVR入力と接触または実験的自動VR整列が必要です。

`tc-mocap --demo --demo-no-vr --no-open --no-download` で、VR入力を生成せず3台の合成カメラから校正を試せます。
デモも通常の品質ゲートを使うため不合格になる場合があります。真値校正は別の合成表示用操作です。
