# 依存版・利用条件

Optional detail model: RTMPose-m hand5 SimCC is pinned in
`models/artifacts.json` and `models/manifests/hand.rtmpose-m-hand5.json`.
Archive: 51,270,352 bytes, SHA-256
`45c9e1aa21b8fe33859973c49bce4647645d312e7a226e398a42f9137d44a56d`.
ONNX: 55,080,248 bytes, SHA-256
`39e858936bca0f94c09847d4e70b68a51d6c0adac61f36b457fcadb54621cd29`.
Real graph input is `[batch,3,256,256]`; the loader verifies session metadata.
Both installers share exact URLs/sizes/hashes with no redirects for this asset.
Body tracking remains available without it.
See [ADR 0014](../decisions/0014-detail-keypoints.md) for mappings and limitations.
Real camera/GPU accuracy/performance and training-data/redistribution terms are unverified.

版の根拠はルート `Cargo.lock`、各crateの `Cargo.toml`、`apps/mobile-web/package-lock.json`。ライセンス表記はオフラインのcrate/package metadataから取得した宣言値であり、再配布物全体の法的審査完了を意味しない。

## ツールチェーンと対象環境

| 対象 | 固定版または確認値 | 根拠・扱い |
|---|---|---|
| Rust | 1.93.1 | `rust-toolchain.toml`、rustfmt/clippyを指定。workspaceのrust-version下限は1.93 |
| Rust edition / lock形式 | 2024 / 4 | `Cargo.toml` / `Cargo.lock` |
| Node | 24 | Node 24を使用。厳密な版固定はない |
| npm | lockfileVersion 3対応 | 厳密なnpm版固定はない |
| OS | Windows 11 x64 | GPU推論性能は未検証 |
| ONNX Runtime DLL / C API | DirectML 1.24.2 / API 24、DirectML redist 1.15.4 | `models/artifacts.json` が取得物・3 DLLのサイズとSHA-256を固定。実DLLでテンソル検査・合成DirectML実行済み（CPUとの混在）。実カメラ精度・性能は未検証 |

すべてのCargo検証・再現コマンドは `--offline --locked` を用いる。lock不整合はエラーとして扱う。rustfmtは `cargo --offline fmt -p <crate>`。npmのresolved URLやCargo registry URLは依存の取得元メタデータであり、撮影プロセスの通信先ではない。

## Rust外部直接依存

workspaceに宣言され、少なくとも1つのcrateが直接参照する外部依存を列挙する。build/test依存も含む。用途をまとめて記載し、全推移依存の一覧は `Cargo.lock` を参照する。

| 依存 | 直接依存のlocked版 | metadataのlicense | 用途・実行時通信上の注意 |
|---|---|---|---|
| approx | 0.5.1 | Apache-2.0 | 数値テストのみ、通信なし |
| axum | 0.8.9 | MIT | loopback管理/OSCQuery HTTP。caller指定bind・Host/Origin検証が必要 |
| base64 | 0.22.1 | MIT OR Apache-2.0 | ペアリング符号化、通信なし |
| bytes | 1.12.1 | MIT | フレーム・protobuf・transportバッファ、通信なし |
| hex | 0.4.3 | MIT OR Apache-2.0 | 指紋/SHA表現、通信なし |
| mdns-sd | 0.21.5 | Apache-2.0 OR MIT | OSCQuery発見。LAN multicast、起動時wildcard socketの制約あり |
| miniz_oxide | 0.8.9 | MIT OR Zlib OR Apache-2.0 | 固定USB資産のZIP展開。出力サイズ・CRC・SHA検証、通信なし |
| nalgebra | 0.35.0 | Apache-2.0 | 幾何・融合・姿勢、通信なし |
| ndarray | 0.17.2 | MIT OR Apache-2.0 | ORT tensor、通信なし |
| ort | 2.0.0-rc.13 | MIT OR Apache-2.0 | ONNX Runtime wrapper。default-features=false、load-dynamic、api-24。ビルド時DLLダウンロードなし。指定ローカルDLLのみ、runtime telemetry無効化。実DLL通信未監査 |
| prost | 0.14.4 | Apache-2.0 | protobuf encode/decode、通信なし |
| prost-build | 0.14.4 | Apache-2.0 | build時Rust型生成、実行時に不使用 |
| protox | 0.9.1 | MIT OR Apache-2.0 | build時protoコンパイル、外部protoc取得不要 |
| qrcode | 0.14.1 | MIT OR Apache-2.0 | ローカル招待SVG、外部サービス不要 |
| rand | 0.9.5 | MIT OR Apache-2.0 | 招待・room乱数、合成入力、通信なし |
| ring | 0.17.14 | Apache-2.0 AND ISC | 暗号・署名検証、通信なし |
| rosc | 0.11.4 | MIT/Apache-2.0 | OSC codec。metadataの表記を保持。UDP送受信はbridge側 |
| serde | 1.0.229 | MIT OR Apache-2.0 | 設定・契約型、通信なし |
| serde_json | 1.0.151 | MIT OR Apache-2.0 | manifest・設定・管理応答、通信なし |
| sha2 | 0.10.9 | MIT OR Apache-2.0 | 重みSHA・指紋、通信なし |
| thiserror | 2.0.21 | MIT OR Apache-2.0 | エラー型、通信なし |
| tokio | 1.53.2 | MIT | 非同期runtime/ローカルsocket。実通信先はcallerが制限 |
| tokio-tungstenite | 0.30.0 | MIT | mistlibのloopbackシグナリングrelay統合試験。ライブラリ自体にLAN制限を期待しない |
| mistlib-native | 0.8.0-beta.6 / rev `fdf974c4898eba069327ea3bbf28a63972477ecf` | MPL-2.0 | Nostr公開シグナリングとWebRTC。ICE+QUICは無効。同revのquinn-proto・webrtc-dtls・webrtc-ice・webrtc-sctpパッチを適用。空ICE・E2E linkを適用、上流経路/保存制御の制約あり |
| tower-http | 0.7.1 | MIT | ローカル静的配信・HTTPヘッダー、外部取得なし |
| tracing | 0.1.44 | MIT | ローカルログ。payload・座標・画像・秘密を出力しない |
| tracing-subscriber | 0.3.23 | MIT | ローカルログ購読。upload機能を構成しない |
| windows | 0.62.2 | MIT OR Apache-2.0 | Media Foundation / COM / QPC / WinHTTP API。WinHTTPは固定HTTPS資産取得のみ。カメラ取得・オンライン取得の実測なし |
| windows-core | 0.62.2 | MIT OR Apache-2.0 | Windows FFI、外部通信経路ではない |

同名の推移依存として `base64 0.23.1`、`rand 0.10.3`、`tokio-tungstenite 0.29.0` もlockに存在する。これらをworkspaceの直接依存版と混同しない。上の「通信なし」は依存の用途・読解に基づく整理であり、バイナリ・OS・全推移依存の無通信実測保証ではない。

LANサーバー撤去によりworkspaceの `axum-server`・`rustls`・`rcgen` 直接依存は削除した。
`rustls 0.23.45` と `rcgen 0.13.2` はmistlib/WebRTCの推移依存として残る。旧ローカルCA機能の残存ではない。

## Rust内部直接依存

全てpath依存、locked版0.1.0、workspace宣言ライセンスMPL-2.0。外部取得はない。

| 依存 | 用途 |
|---|---|
| mocap-core | 共通型・座標・時計・trait |
| mocap-protocol | protobufと入力検証 |
| mocap-privacy-policy | 宛先・同意・ログ制約 |
| mocap-capture | カメラtrait・最新フレーム |
| mocap-capture-mf | Windows USB取得 |
| mocap-inference | manifest・前後処理・推論trait |
| mocap-inference-ort | ローカルDLL推論 |
| mocap-transport | transport trait |
| mocap-transport-mistlib | mistlib-native通信と認証済みLinkedTransport |
| mocap-link | QR/SAS承認・resume・端末間暗号化 |
| mocap-charuco | Rust/WASM ChArUco検出・実寸SVG |
| mocap-calibration | 数値校正・VR整列 |
| mocap-time-sync | 時計写像・品質 |
| mocap-body-fusion | 多眼融合・3点姿勢 |
| mocap-vrchat-bridge | OSC/OSCQuery/mDNS |
| mocap-diagnostics | 数値集計 |
| mocap-synthetic-input | 合成観測・故障生成 |
| mocap-camera-registry | 参加状態・寄与重み |
| mocap-local-server | loopback管理HTTP・所有者専用保存 |
| mocap-eval | 合成評価アプリのcrate。現時点で他crateの直接依存ではない |

`mocap-desktop 0.1.0` はworkspaceの実行アプリであり依存先ではない。mistlibは固定revを採用した（[ADR 0008と残存制約](../decisions/0008-mistlib-only-transport.md)）。上流全依存・ライセンスの製品SBOM審査は要確認。

## npm直接依存

全版はpackage-lockの `node_modules/<package>` と一致。ライセンスはインストール済みpackage.jsonの宣言。runtime/devの区別は `apps/mobile-web/package.json` に従う。

| package | locked版 | license | 区分・用途・通信 |
|---|---|---|---|
| @bufbuild/protobuf | 2.16.0 | (Apache-2.0 AND BSD-3-Clause) | runtime、protobuf codec。外部取得不要 |
| @mediapipe/tasks-vision | 1.1.0 | Apache-2.0 | runtime、端末内推論。WASM・modelは同一オリジン。性能統計POST（60秒周期）を含むためビルド時除去・CSP・要求ガードを適用、通信実測未実施 |
| @tik-choco/mistlib | 0.8.0-beta.6 | MPL-2.0 | runtime、NostrシグナリングとWebRTC。固定同一オリジンWASM、空ICEを読み戻して検査 |
| @bufbuild/buf | 1.73.0 | Apache-2.0 | dev、ローカルproto生成。外部registry/plugin取得を必要とする構成を用いない |
| @bufbuild/protoc-gen-es | 2.16.0 | Apache-2.0 | dev、ローカルTypeScript型生成 |
| typescript | 7.0.2 | Apache-2.0 | dev、型検査 |
| vite | 8.3.3 | MIT | dev、PWAビルド。開発serverは本番HTTPSの代替ではない |
| vitest | 5.0.3 | MIT | dev、Node上の単体テスト |

## 重み・runtime配布

ONNX重み、MediaPipe `.task`、ONNX Runtime DLL、生成WASMはリポジトリに同梱しない。USB推論の不足資産は起動時にバックグラウンドで自動取得し、同意クリックは不要。`--no-download` でネットワーク取得を無効化できる。Nodeの `node scripts/install-usb-models.mjs --from <archive-dir>` はオフライン設置に使う。両方式は `models/artifacts.json` のURL・許可リダイレクト・サイズ・SHA-256を共有する。取得先は `www.nuget.org`、`globalcdn.nuget.org`、`download.openmmlab.com` の固定HTTPSファイルのみで、観測やテレメトリーは送らない。テンプレートの `TO_BE_PINNED` はロード不可。PWAのMediaPipe重みSHAは `fetch-pose-model.mjs` に固定し、Pagesビルド時に取得して静的サイトが同梱する。PWA実行時は同一オリジンから読む。権利・再配布条件の確認は別途必要。[ADR 0009](../decisions/0009-model-auto-download.md) を参照。

| USB取得物 | 固定版・重みSHA-256 | 条件・確認範囲 |
|---|---|---|
| ONNX Runtime DirectML / DirectML redist | 1.24.2 / 1.15.4。アーカイブと3 DLLのサイズ・SHA-256は共通取得表で固定 | ORTはMIT、DirectMLはredist利用条件。再配布全体の審査は未完了 |
| YOLOX-tiny HumanArt ONNX | 6f3252f9 / `ceb11c07298f95c50d7c5abeb906d03340c85f23aa79e3e66966e7fb6c307250` | 上流のcode/weights宣言はApache-2.0。学習データ条件は非商用/研究限定を含みうるため未検証、redistributionはunverified |
| RTMW-dw-l-m 256x192 ONNX | 20231122 / `68db326c5c6f3273456f803eae0faf5440478369f2c3ee67258d2f36512e8d76` | 上流のcode/weights宣言はApache-2.0。Cocktail14学習データ条件は未検証、redistributionはunverified |

両モデルの実DLLによる入出力名・形状・dtype確認済み。合成スモークで両方にDmlExecutionProviderとCPUExecutionProviderを観測した。実カメラ、長時間動作、追跡精度は未検証。

配布前にDLL・依存DLL・重み・WASMを含むSBOM、各ファイルのSHA、license/NOTICEを固定する。DLLのversion string/API検査は署名・全バイナリハッシュ検証の代替ではない。オフライン準備と実行の手順は [H02](../hardware-test-procedures.md#h02)、[H04](../hardware-test-procedures.md#h04)。モデル不在時のビルド成功を推論成立と解釈しない。
