# tc-mocap desktop

追跡画面のVMCを有効にすると、VRなし・デモでも `127.0.0.1:39539` へ骨格を送れます。
VRChat OSCと同時利用可。部分・補間した骨を送り、未観測部位は既定で省略します。
「見えない部位を直立に戻す」は2秒の欠測後に直立へ戻します。LAN宛先は起動ごとに保存して承認。
CLIは `--vmc` / `--no-vmc` / `--vmc-target <IP:port>` / `--vmc-idle-unseen`。
受信側の正規化T-pose互換性と実アプリ動作は未検証です。[VMCの制約](../../crates/vmc-out/README.md)

`cargo run --offline -p mocap-desktop -- --demo --no-open --no-download` で、VR・スマホ・
実カメラなしに動作を試せます。管理画面に「デモカメラ 1〜3」が現れ、未校正でも2D検出を
確認できます。通常の「VRで校正」で収集を試すか、プレビューのデモ校正
（`POST /api/admin/demo/calibrate`）で真値の内部・外部校正と床 `y=0` を適用してください。
3D表示には合成真値も含まれます。これは実機精度の測定ではありません。
データ領域は指定先の `demo/` 以下に分離され、通常の設定・校正・ペアリングは読み書きしません。
`--demo` 自体とデモ設定は保存せず、起動するたび未校正から始めます。
デモではOSC送信・VR受信・OSCQuery・スマホ接続・USB撮影・資産の自動取得を停止します。
`--print-config` は実行中のみの `demo` と分離先ディレクトリを表示します。

Start with `cargo run --offline -p mocap-desktop --`. No LAN address is required.
The application prints its loopback administration URL and opens the browser on first run.
Administration assets are embedded in the executable; no working-directory layout is required.
An explicit `--admin-ui-dir` serves a validated local asset directory instead.
Use `--open` to open it again, or `--no-open` to suppress opening. `--help` lists the remaining settings.

Startup verifies pinned USB models and runtimes in a background task and downloads missing or
damaged files automatically. The administration UI displays progress and retry controls;
USB capture becomes available after setup without restarting. `--no-download` saves
`auto_download_models: false` in the configuration. Restore it to `true` to enable downloads again.
For offline installation, use `node scripts/install-usb-models.mjs --from <archive-dir>`.
See [model assets and their separate license conditions](../../models/README.md).

The PC serves administration on 127.0.0.1 only. It exposes no LAN HTTP/WSS listener,
CA download, or HTTP phone-pairing API. Phones load the static HTTPS PWA (configurable
with `--pwa-url`) and communicate using mistlib WebRTC data channels with empty ICE
servers. Nostr relays and their relay-list fetch carry signaling metadata only.
No application data is sent through signaling, public STUN/TURN, or a fallback relay.

Open pairing in the PC UI, scan the QR, compare the six-digit SAS displayed on both
devices, then approve the request. The invite is single-use and expires after 120 seconds.
The invite URL is available only as QR SVG. PC identity, room, PC peer ID, and approved
public device keys persist in protected local files so an approved phone can resume.
Revocation closes a connected link and prevents further resumption. Persisted state
must remain consistent; malformed or inaccessible private stores fail closed.

If mistlib startup fails, the administration UI remains available and displays failed
signaling. There is no alternative phone connection path. Current mistlib cannot report
its selected ICE endpoints: authenticated peer paths are shown as unknown. A connected
status indicates an authenticated peer, not independently verified relay reachability.
The upstream direct-send API still performs route lookup, and its receive callback omits
hop evidence. Atomic prevention of an overlay hop, selected ICE endpoint verification,
and complete upstream storage-protocol disabling need upstream API changes; see the
[transport limitations](../../crates/transport-mistlib/README.md).

OSC stays on loopback for PCVR. Standalone use requires an explicit approved private
address (`--quest-address IP:port`); the receive interface is derived from the route to
that address. OSC output requires valid calibration and VR alignment.

Administration status includes camera placement hints at up to 5 Hz, with a 1 s
appearance delay and 2 s clearing delay. They suggest camera coverage improvements;
they never instruct a person wearing VR to move. Good views use fusion's score,
visibility and timing gates (without a motion-speed penalty); hip/chest require both
hips/shoulders, and feet require a heel and at least one toe. Baselines below 20 degrees
(the acute ray angle) and azimuth gaps over 90 degrees flag insufficient coverage.
Gap directions use fused torso yaw; stale or missing body observations are unavailable.
These are geometric heuristics, not measured accuracy guarantees.
Contact alignment status retains entered board points and per-hand sample counts
across page reloads and a failed finish, until canceled or restarted. Ready means all
fit and validation points have the estimator's minimum sample count (currently three
per point, combined across hands); finishing still checks stability and geometry.

Old JSON settings for lan_ip, https_port, ca_port, pwa_dist, and the old test override
are ignored with warnings. Genuinely unknown keys remain errors. Retired CLI flags
are rejected. ONNX Runtime and model settings still require both local paths together.

Offline tests use bounded in-process raw channels and real mocap-link device/PC state
machines; they do not exercise a camera, GPU, phone, Nostr relay, WebRTC LAN path,
Quest, or VRChat. Those hardware and packet audits remain unverified. The pinned
mistlib dependency still uses rustls/rcgen internally for signaling/WebRTC; removing
the LAN server removes this application's TLS/CA ownership, not those upstream uses.

Camera video and intermediate data remain local to the capture device and approved PC.
Final tracker poses pass to VRChat through local OSC; VRChat's subsequent network activity
is outside this application's privacy boundary.

### VRなしで試す（実験的）

2〜4台の固定カメラを開始し、校正方法から「VRなしで校正（身長を入力）」を選びます。
身長をcmで入力し、すべてのカメラに両耳から足先まで映して3秒まっすぐ立ち、その後20〜30秒歩いて腕を回してください。
検証に合格した結果を採用すると、VRなしで3Dプレビューや自分のVRMを確認できます。
不合格時は表示された理由を直してやり直してください。単眼は対応しません。
入力身長と身体比率による尺度・床・実寸精度は実機未検証です。2台はカメラ間の整合性だけの低信頼モードです。
VRChatへの送信には、後からVR入力と接触または実験的自動VR整列が必要です。

`tc-mocap --demo --demo-no-vr --no-open --no-download` で、VR入力を生成せず3台の合成カメラから校正を試せます。
デモも通常の品質ゲートを使うため不合格になる場合があります。真値校正は別の合成表示用操作です。
