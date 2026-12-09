# tc-mocap

[English README](README.md) · [简体中文 README](README.zh.md)

## 試し方を選ぶ

- **ブラウザーで試す。** [ブラウザーで動きのサンプルを試す](https://tik-choco.github.io/tc-mocap/)。カメラ、Rustのインストール、リポジトリのチェックアウトは不要です。
- **Windowsアプリ。** [デスクトップアプリをダウンロード](#windowsアプリをダウンロード)します。Rustのインストールやリポジトリのチェックアウトは不要です。
- **ローカルデモ。** リポジトリをチェックアウトし、`rust-toolchain.toml` 指定のRustで[ローカルデモを起動](#ローカルデモを起動)します。依存関係が未取得の場合はインターネット接続が必要です。カメラ、VRヘッドセット、外部の受信アプリは不要です。
- **実カメラでトラッキング。** USBカメラまたはスマートフォンと指定のRustを使うセットアップは[はじめ方](#はじめ方)を参照してください。初期対象は Quest 3 + Windows 11 x64 上の VRChat です。実験段階で、実機での動作は未検証です。

### Windowsアプリをダウンロード

1. [GitHub Releases](https://github.com/tik-choco/tc-mocap/releases) から `tc-mocap-v<version>-windows-x64.zip` をダウンロードし、すべて展開します。
2. `tc-mocap.exe` を実行します。初回はセットアップページがブラウザーで開きます。2回目以降は `Admin:` に表示されたローカルURLを開くか、`--open` を付けて起動します。使用中はコンソール画面を閉じないでください。
3. [カメラの追加](#はじめ方)へ進みます。カメラなしで試す場合は `.\tc-mocap.exe --demo --open` を実行します。

対象は Windows 11 x64 です。コード署名がないため、SmartScreenの警告が出ることがあります。チェックサムはリリースページの `SHA256SUMS.txt` にあります。
USBカメラ用のモデルと実行環境は同梱せず、初回起動時にアプリが取得します（[利用条件](models/README.md)）。Microsoft Visual C++ 再頒布可能パッケージ（x64）が必要な場合があります。

### ローカルデモを起動

`rust-toolchain.toml` で指定されたRustツールチェーンをインストールし、リポジトリのルートで以下のコマンドを実行します。

**依存関係が不足している場合:** インターネットに接続し、次のコマンドを一度実行して、ロックファイルで指定されたCargoの依存関係をキャッシュします。

```sh
cargo fetch --locked
```

**依存関係がキャッシュ済みの場合:** 取得手順は省略できます。キャッシュの準備ができたら、デモをオフラインで起動します。

```sh
cargo demo
```

ブラウザーでセットアップページが開きます。言語選択で **日本語** を選んでから **動きのプレビューを開始** を選ぶと、合成データで骨格が動く様子を確認できます。ページが自動で開かない場合は、`Admin:` に表示されたローカルURLを開いてください。
カメラ、VRヘッドセット、外部の受信アプリは不要です。

実際のカメラでトラッキングするには、デモを終了し、[はじめ方](#はじめ方)に沿ってカメラを追加・校正します。
VRChatには **VRChat OSC**、VMC対応の受信アプリには **VMC** を選びます。

## 概要

カメラを使うVR向けフルボディトラッキング。初期対象は Quest 3 + Windows 11 x64 上の VRChat です。
USBカメラとスマートフォンのブラウザで人体関節を推定し、PCで腰・両足のトラッカーに統合してOSCでVRChatへ送ります。

> **状態: 実験段階。実機の受け入れ試験は未検証です。**
> 自動テストは合成データ・ローカル接続・モックを使います。実カメラ、スマートフォン、公開Nostrリレー、LAN WebRTC、VRChatと併用したGPU性能、Quest、VRChat互換性は未検証です。合成評価を実機の精度・遅延の保証とはしません。

## 出力

VRありはVRChat OSC、VRなしは追跡画面のVMCを使えます。同時出力も可能です。
VMCは既定 `127.0.0.1:39539`、`--demo`でも利用でき、部分・補間した骨も送ります。
未観測部位は既定で送信しません。「見えない部位を直立に戻す」で2秒後から直立へ戻せます。
LAN宛先は起動ごとに承認が必要です。受信側は正規化T-poseのリターゲットを使用してください。
実受信アプリとの互換性は未検証です。[VMCの制約](crates/vmc-out/README.md)

### SteamVRモード（実験的）

両方をビルドし、releaseディレクトリで `driver_tc_mocap.dll` を `tc-mocap.exe` と同じ場所に置きます。

```powershell
cargo build -p mocap-desktop -p mocap-steamvr-driver --release --locked
```

**設定 → 追跡 → SteamVR** で **SteamVRで使う（実験的）** を有効にし、**ドライバーを登録** を押してからSteamVRを再起動します。
HMDと両コントローラーを使ってVRで校正します。このモードではVRChatへのOSCトラッカー送信を停止します。
実機での動作は未検証です。[SteamVR仕様](specs/steamvr.md)

## はじめ方

必要なものは Windows 11 x64 と `rust-toolchain.toml` 指定のRustです。
PWA開発や任意のオフラインインストーラーにはNode.js 24以上を使います。
まず固定カメラ・1人・明るく安全な床面で試してください。スマートフォンとPCは同じLANに接続します。
公開PWAの読み込みとNostrシグナリングにはインターネット接続が必要です。

リポジトリのルートで[モデル・実行環境の利用条件](models/README.md)を確認し、起動します。

```powershell
cargo build -p mocap-desktop --release --locked --offline --target-dir target/build
.\target\build\release\tc-mocap.exe --open
```

`just` があれば、`just release` でデスクトップアプリをビルド、`just run-release` でビルドして起動できます。
`just build` と `just run` はdebug版です。アプリの引数は `just run-release --no-open` のように続けて指定します。
引数はレシピのシェルで解釈されるため、空白を含むパスは内側の引用符を残して、
PowerShellでは `just run --data-dir "'target/local data'" --print-config` のように指定してください。
出力先はCargoの既定（通常は `target`、`CARGO_TARGET_DIR` 指定時はその場所）です。
依存を取得せずビルドする場合は環境変数 `CARGO_NET_OFFLINE=true` を設定します。

USBモデル・DLLは起動時にバックグラウンドで固定サイズとSHA-256を確認し、不足・破損分を自動取得します。
手動のモデル配置や同意クリックは不要です。管理UIで進捗を確認でき、失敗後は再試行できます。
取得処理は撮影・OSC出力から独立しています。`--no-download` でネットワーク取得を止めても、配置済み資産は使えます。
この指定は `auto_download_models: false` として保存されます。再度有効にする場合は `config.json` を `true` に変更します。
オフライン用アーカイブがある場合は `node scripts/install-usb-models.mjs --from <archive-dir>` で配置します。
既定の配置先は `%LOCALAPPDATA%\tc-mocap`。変更する場合はインストーラーとアプリの両方に `--data-dir <dir>` を指定します。
`tc-mocap --print-config` で設定を確認でき、`--no-open` でブラウザの自動起動を止めます。
オフラインビルドには事前取得済みのRust依存が必要です。

PCで表示された管理URL（既定 `http://127.0.0.1:8787/`）を開き、次の順に進めます。

1. **カメラを追加:** USB一覧を更新し、対応モードを選んで取得を開始します。スマートフォンは「招待を開く・QRを表示」からQRを読み取り、両画面の6桁SASを照合してPCで承認します。端末側で撮影を開始し、ページを表示したままにします。招待は120秒・単回使用です。
2. **VRで校正:** 印刷は不要です。VRChatでOSCと「Allow Sending Head and Wrist VR Tracking OSC Data」を有効にし、頭・手首入力の鮮度を確認します。VRを装着し、稼働中のカメラをまとめて校正します。案内に従って手を画面の端まで動かし、安全な範囲で前後に動き、手首をひねり、両耳が見えるようにします。収集を終えて計算を待ち、結果を確認して合格時のみ採用します。直接VR空間に校正するので、別のボード→VR整列は不要です。この方式と閾値は実験的で実機未検証です。1台の結果は低信頼、2台はカメラを除外した検証がありません。OSC出力に必要なVR空間・床の確認には2台以上が必要です。
3. **トラッキング:** 両足を2台以上のカメラに映して静止し、床とVR空間の確認を待ちます。床の自動推定ができなければ、VR座標で実測した床の高さを入力します。手動入力でもVR空間の確認は省略されません。カメラ・時計・トラッカー・OSCの状態を確認し、停止中なら出力を有効にします。VRChatの「Calibrate FBT」は別途行います。カメラ移動やリセンター・プレイスペース変更後は再校正します。保存した校正の再利用時もVR空間の確認が終わるまで出力しません。「緊急停止」はPC取得とOSCを止めます。スマートフォンの撮影は各端末でも停止してください。

**「精度を上げる（任意）: ボードを使う」** にChArUcoの手順があります。ボード定義を保存し、SVGを100%で印刷してマス・マーカーの辺長を実測し、硬い平面に貼ります。構成が一致する校正済みの内部パラメーターは、次のVR校正で利用できます。従来の床ボード校正と接触VR整列も別の経路として利用できます。ボード世界とVR世界のカメラは混在して統合できません。実機での精度向上は未検証です。[実機試験手順](specs/hardware-test-procedures.md#h07)も参照してください。

スマートフォンの既定URLは `https://tik-choco.github.io/tc-mocap/` ですが、公開配置と到達性は未検証です。
自身の公開静的PWAを使う場合は、招待を開く前に `--pwa-url <https-url>` で指定します。
モデル・WASMを含む配信準備は[PWAのビルド手順](apps/mobile-web/README.md#build-and-deploy)、
計測と障害試験は[実機試験手順](specs/hardware-test-procedures.md)を参照してください。

## プライバシー

- スマートフォン通信は **mistlib WebRTCデータチャネルのみ**で、`iceServers: []` を使います。STUN/TURNやアプリケーションデータの外部中継へ切り替えません。PCの管理UI/APIは `127.0.0.1` のみ、PWAは公開静的HTTPSホストで配信します。
- 公開Nostrリレーとリレー一覧取得は接続確立のために許可します。PCごとの秘密でSDP・DTLS fingerprintを含むシグナリングを保護し、アプリデータはWebRTCのDTLSで暗号化します。`mocap-link` v2は長期鍵pin・署名・単回招待・SAS承認を検証します。時刻・サイズ・配送メタデータはリレーに見えます。現在の秘密の保持者がリレーも制御すると他端末の通信を攻撃できるため、招待QRは共有しないでください。端末失効時は秘密を更新し、未接続の端末は新しいQRが必要です。
- 既定は `keypoints_only`。映像はスマートフォン内に留め、顔の点を除く人体関節・時刻・品質・校正角点を承認済みPCへ送ります。音声取得・既定録画・分析・クラッシュ送信は行いません。モデルとWASMはPWAに同梱し、実行時に第三者からモデルを取得しません。
- PCの資産取得先は `www.nuget.org`・`globalcdn.nuget.org`・`download.openmmlab.com` のみです。[models/artifacts.json](models/artifacts.json) に固定したHTTPSファイルとファイル別のリダイレクト先だけを使い、観測データやテレメトリーは送りません。`--no-download` はこの取得を止めます。PWA読み込みやNostrシグナリングは別です。
- データの境界はLAN内とする設計です。映像・関節・校正payloadを公開シグナリングサービスへ送りません。最終トラッカー姿勢はアバターに反映され、VRChat自身が通信します。OS・ブラウザ・VRChatの通信は本アプリと区別します。
- **実ネットワークでのLAN限定は未検証です。** 空のICE設定はhost候補に限定しますが、公開IPv6・VPN・複数NICを含む実際の選択経路が私有LAN内に収まる証明にはなりません。mistlibの経路・保存制御にも残課題があります。[ADR 0008](specs/decisions/0008-mistlib-only-transport.md)を参照してください。接続失敗は表示し、別トランスポートへ切り替えません。

`node scripts/privacy-audit.mjs` はソースとビルド出力の静的検査です。PWAビルドはMediaPipeの外部ログ送信を無効化し、依存コードの形状が変わったら失敗します。
静的検査やCSPは防御策であり、実際の通信の確認にはパケット採取が必要です。

## 開発・設計資料

構成と検証コマンドは[英語README](README.md#development-checks)にあります。npm依存・Rust依存・PWAモデルを事前に配置してください。

- 座標・時刻・床ボード: [conventions.md](specs/conventions.md)
- 認証・暗号化: [link-protocol.md](specs/link-protocol.md)
- 管理UIとの契約: [admin-api.md](specs/admin-api.md)
- VRChat OSC: [vrchat-osc.md](specs/vrchat-osc.md)
- 決定記録と受け入れ: [decisions/](specs/decisions/)、[ACCEPTANCE.md](specs/ACCEPTANCE.md)

## 既知の制約

`lan_video`・ネイティブモバイルアプリは未対応です。単眼は低精度の補完、自動VR整列は実験的機能です。
モデルの学習データ条件と重み再配布は未確認です。実機・公開配信・パケット監査・長時間運転の試験が残っています。

## ライセンス

本リポジトリのコードはMPL-2.0（`LICENSE`）。
モデルとサードパーティ実行環境には別の条件があります。利用・配布前に[models/README.md](models/README.md)と
[dependency-lock.md](specs/p0/dependency-lock.md)を確認してください。

### VRなしで試す（実験的）

2〜4台の固定カメラを開始し、校正方法から「VRなしで校正（身長を入力）」を選びます。
身長をcmで入力し、すべてのカメラに両耳から足先まで映して3秒まっすぐ立ち、その後20〜30秒歩いて腕を回してください。
検証に合格した結果を採用すると、VRなしで3Dプレビューや自分のVRMを確認できます。
不合格時は表示された理由を直してやり直してください。単眼は対応しません。
入力身長と身体比率による尺度・床・実寸精度は実機未検証です。2台はカメラ間の整合性だけの低信頼モードです。
VRChatへの送信には、後からVR入力と接触または実験的自動VR整列が必要です。

`tc-mocap --demo --demo-no-vr --no-open --no-download` で、VR入力を生成せず3台の合成カメラから校正を試せます。
デモも通常の品質ゲートを使うため不合格になる場合があります。真値校正は別の合成表示用操作です。
