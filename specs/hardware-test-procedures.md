# 実機試験手順

基準: [ACCEPTANCE.md](ACCEPTANCE.md)、[ADR 0008](decisions/0008-mistlib-only-transport.md)、[ADR 0010](decisions/0010-vr-anchored-calibration.md)。以下は利用者が実行する手順であり、**全項目の実機受け入れは未検証/unverified**。USB列挙と合成入力によるONNX Runtime/DirectMLスモークは実施済みですが、実カメラ取得・人体精度・電話・公開リレー・LAN WebRTC・Quest・VRChatは未検証です。合成GPUスモークを実カメラの性能結果にはしません。VR校正・床推定・空間監視の閾値も実機未調整です。

手順の試行時間・試料数は試験計画値、受け入れの合格値は設計目標。計測後の値だけを測定値と記載する。OSのメニュー名は版・端末で異なるため、実際の表示名と手順差分も記録する。

## 共通準備と記録

1. 安全な床面を確保し、校正・治具操作はVR装着前または補助者のいる状態で行う。全身が入る固定カメラ、1人、明るい室内から開始する。
2. [models/README.md](../models/README.md)で利用条件を確認し、起動後の管理UIで固定DLL・重みの自動取得完了を待つ。オフラインでは検証済みアーカイブを手動配置して`--no-download`で起動する。PWAはモデル・JS/WASMを含む公開静的HTTPSサイトから読み込む。撮影・出力経路では取得を行わず、任意更新・外部データ経路へのfallbackを使わない。学習データ条件と重み再配布は未確認なので、配布可と推定しない。
3. 配布版/ソースrevision、OS・browser・VRChat版、GPU/driver、DLL/EP、モデルID/SHA、カメラ台数と匿名ラベル、実解像度/fps/format、配置/照明を記録する。公開レポートに機器serial、私有鍵、招待QR/秘密、個人名、個人のホームパス、実LANアドレスを載せない。
4. 既定は「カメラを追加→VRで校正→追跡」で印刷不要。VR校正の採用、床推定、VR空間確認、VRChatのアバターFBT校正を別々に記録する。任意のボード経路ではボード校正・VR整列も区別する。lens/crop/focusの契約不足によるデスクトップの導出値と実機の確認値を区別する。未固定focus/exposure/WBの制約と再校正監視の状態を記録する。
5. 各runにID・開始/終了時刻・条件・標本数・欠測数・mean/p50/p95・測定不確実性・合否・停止理由を記録する。通常ログは数値集計のみ。精度比較に必要な座標や映像は明示選択した診断用ローカル保存先でだけ扱い、保管期間・削除を定め、公開しない。記録手段未実装なら取得済みと扱わず阻害要因を残す。

Cargoコマンドはrepo rootのPowerShellで実行する。全てoffline、`--locked`でlock更新を防ぐ。Rust/npm依存は事前取得が必要。管理APIは [admin-api.md](admin-api.md)、認証・暗号化は [link-protocol.md](link-protocol.md) に従う。管理UI/APIは127.0.0.1のみ。PCにLAN HTTP/WSS APIを公開しない。

```powershell
cargo build -p mocap-desktop --release --locked --offline
.\target\release\tc-mocap.exe --open
```

モデル用アーカイブがある場合は `node scripts/install-usb-models.mjs --from <archive-dir>` で外部接続なしに配置する。配置先変更時はインストーラーとアプリに `--data-dir <dir>` を指定する。`--no-download`は保存設定の`auto_download_models`をfalseにするため、再有効化は設定をtrueに戻す。既定管理URLは `http://127.0.0.1:8787/`。電話用の既定URLは `https://tik-choco.github.io/tc-mocap/`（公開配置・到達性は未検証）。別の配信先は起動時に `--pwa-url <https-url>` を指定する。

<a id="h01"></a>
## H01 USB取得probe

対象: F06、USB経路。カメラ画像を保存しないprobeを使う。

1. Windowsのカメラ設定で当該利用者とデスクトップアプリのアクセスを許可し、他の撮影アプリを閉じる。拒否時は権限原因を記録し、取得成功としない。
2. `cargo run -p mocap-capture-mf --example list_cameras --offline --locked` を実行し、使用するindexをローカルで確認する。列挙のデバイス識別情報を公開レポートに転記しない。
3. `cargo run -p mocap-capture-mf --example capture_probe --offline --locked -- <index> 30` を実行する（30秒は手順値）。引数なしならindex 0・5秒。実例は `-- 0 30`。
4. `Actual mode`、controls、Captured/consumed/measured fps/drops/mean callback interval、driver/arrival timestamp件数、終了コードを記録する。probeは列挙された最初の対応modeを選ぶため、希望する60 fpsの試験とは限らない。
5. 統合管理APIで希望modeを指定し実modeを読み戻す別runを行う。実fps、露出/focus/WB lockの結果、未対応制御を記録する。手ぶれ補正の固定は現行保証しない。
6. probe/統合取得中にUSBを抜き、エラー通知、camera除外、他cameraの継続、停止でデバイス解放を確認する。再接続は新epoch・時計・校正再検証を確認してから使用する。統合後の復帰はH10へ。

合格: 希望modeの実設定が確認でき、取得/停止/喪失が明示的に扱われる。撮影時刻の検証はH09を別途実施。既存のアクセス拒否をfps=0という測定結果にはしない。

<a id="h02"></a>
## H02 ORT配置とベンチマーク

対象: A06、PC推論。[models/README.md](../models/README.md)、[ADR 0003](decisions/0003-inference-runtime.md) を参照。

1. 共通準備でSHA固定モデルとWindows x64 DirectML実行環境の取得完了を待つ。既定は `%LOCALAPPDATA%\tc-mocap`。DLL・モデルの版/SHA・利用条件を記録する。管理UI「はじめに」のUSB推論準備がreadyになり、取得中は進捗、失敗時は理由と再試行が表示されることを確認する。ネットワーク遮断時に失敗が明示され、オフライン配置後の再試行では外部取得なしにreadyへ戻ることも確認する。
2. 合成入力のmetadata検査とDirectMLスモークは、実カメラを使わず別プロセスで実施する。以下は既定配置先の場合。

   ```powershell
   $mocapData = Join-Path $env:LOCALAPPDATA 'tc-mocap'
   cargo run -p mocap-inference-ort --example inspect_model --offline --locked -- "$mocapData/runtime/onnxruntime.dll" "$mocapData/models/person-detector.onnx" "$mocapData/models/wholebody.onnx"
   $env:MOCAP_USB_DATA_DIR = $mocapData
   cargo test -p mocap-inference-ort --release --offline --locked directml_usb_pipeline_smoke -- --ignored --nocapture
   Remove-Item Env:MOCAP_USB_DATA_DIR
   ```

3. 同じ姿勢モデルで反復ベンチマークを実施する。既定セットはDirectMLを用いる。

   ```powershell
   $env:MOCAP_ORT_DYLIB = "$mocapData/runtime/onnxruntime.dll"
   cargo run -p mocap-inference-ort --example ort_bench --release --offline --locked -- "$mocapData/models/wholebody.json" "$mocapData/models" 100 directml
   Remove-Item Env:MOCAP_ORT_DYLIB
   ```

4. 実kernel EP（混在ならCPU+GPU）、construction、first run、estimate p50/p95、標本数を記録する。GPU選択時のCPU-only fallback・EP不明・DLL不正・SHA不一致がエラーになることを別runで確認する。CPU比較は最後の引数を明示的に `cpu` とした別プロセスで行う。GPU混在graphのCPUノードゼロを保証するものではない。
5. 管理UIでUSB取得を開始し、検出→ROI→姿勢推論の実fps/p95をH01と合わせて測定する。平坦な合成画像の人物未検出と実場面の失敗を区別する。人体精度はH07、VRChat同時負荷はH09で評価する。

`ort_bench` は640×480合成RGBと明示ROIを使い、detectorなし。表示のend-to-endはestimate呼出区間であり、カメラ撮影→OSCのE2Eではない。合成スモーク成功を実機受け入れとしない。

<a id="h03"></a>
## H03 招待・SAS承認・端末失効

対象: P05、C05。[link-protocol.md](link-protocol.md) に従う。OSの証明書導入は不要。公開PWAが正しいHTTPSで配信されていることを確認する。

1. 電話とPCを同じLANへ接続し、PC管理UI「カメラを追加」で「招待を開く・QRを表示」を押す。受付は120秒・単回使用で、期限後または閉じた後はQRを返さないことを確認する。
2. 電話でQRを読み取る。招待fragmentがすぐ消え、query・Referer・通常ログ・永続storeへ秘密が残らないことを確認する。QR・URL・秘密を診断レポートへ貼らない。
3. 電話とPCの6桁SASが一致することを目視確認し、PCで承認する。承認前・不一致時・拒否時に観測が受理されないことを確認する。期限切れ・招待再使用も別runで拒否を確認する。
4. 承認後だけ電話の公開鍵pinとresume経路が保存され、再訪時には新しい認証済みlinkで再接続できることを確認する。relay/room/peer IDが同じでも、未知鍵や偽identityを受理しない。
5. PCの承認済み端末を失効し、接続終了と次回resume拒否を確認する。電話側で撮影停止→「端末を忘れる」を実行し、IndexedDBの鍵とresume記録が削除されることを確認する。PC側の失効も必要。
6. 新しい招待で再ペアリングし、旧端末鍵・旧暗号record・旧sessionが使用できないことを確認する。秘密storeは停止後に所有者限定の権限と残存を点検する。

記録: OS/browser版、匿名端末ラベル、SAS一致/不一致・承認/拒否・失効結果、停止/再接続時間のみ。招待・鍵・SAS値自体は公開しない。

<a id="h04"></a>
## H04 公開PWA・mistlib観測送信

対象: P05、F06、PWA。H03と、SHA固定モデル/WASMを含む公開PWA配信が前提。

1. Node依存を事前配置し、repo rootでモデル配置・buildを行う。公開PWAはdistの静的HTTPS配信で、desktopからは配信しない。

   ```powershell
   node apps/mobile-web/scripts/fetch-pose-model.mjs --from target/downloads/pose_landmarker_lite.task
   npm.cmd --prefix apps/mobile-web run typecheck
   npm.cmd --prefix apps/mobile-web test
   npm.cmd --prefix apps/mobile-web run build
   node scripts/privacy-audit.mjs
   ```

2. [PWA配信手順](../apps/mobile-web/README.md#build-and-deploy)に従ってdistを配置する。サブパスからモデル・WASM・SWが同一オリジンで解決し、WASM MIMEが正しいことを確認する。静的ホストはアプリ資産だけを扱い、招待fragmentや観測を受信しない。
3. 共通準備のreleaseバイナリを起動し、管理UIでlink signaling状態を確認する。公開relay不通時はfailed/エラーを表示し、管理UIは引き続き応答することを確認する。別トランスポートへ切り替えない。
4. H03のQR/SASを完了し、電話で明示的に撮影開始する。実getSettingsの幅/高さ/fps・focus/exposure/WB、delegate、Worker/代替経路を記録する。PCでHello/Capabilities/CameraDescriptor、TimeSync、接続ごとのsession、epoch、Healthと観測鮮度を確認する。2D観測受信を校正済み3D追跡としない。
5. 既定の「VRで校正」では姿勢観測の送信を続け、PCが生の耳・手首2DとVR姿勢から校正することを確認する。別runで任意のボード校正を開始し、電話内のChArUco検出へ切り替わることを確認する。CalibrationControl→CalibrationObservation→CalibrationFeedback、coverage/段階/案内を両画面で確認する。映像は送らず、ボード校正中は姿勢推論を一時停止する。中止・切断・epoch変更後の遅延観測を受理しない。
6. 画面角度・解像度・レンズを変更し、epoch更新・古いframe破棄・再校正の要否を確認する。画像寸法不一致で停止し、preview鏡像でsemantic左右が変わらないことを確認する。特定できないlens/focusは不明と記録する。
7. 撮影停止で全trackが解放されcamera indicatorが消えることを確認する。画面ロック・非表示・track mute/ended・フレーム停止も試す。再開は明示操作のみ。PC緊急停止はPC取得/OSCを止めるため、電話でも別途停止する。
8. Wi-Fi切断/復帰・PC再起動を試し、新しいlink handshakeとHello等の再送、session/epoch/時計/校正の再検証を確認する。モバイル回線移行・第三者peer・VPN/IPv6経路はH11/H12で監査し、外部データ経路を許容しない。
9. `lan_video` が自動有効化されず、音声track・MediaStreamのmistlib登録・記録が発生しないことを確認する。

記録: 成功/停止理由、session/epoch遷移、実fps/queue/drop/時刻種別と不確実性、delegate、indicator、停止/再接続時間。WANと実ICE経路はH12で判定する。

<a id="h05"></a>
## H05 VRChat頭・手首のOSCQuery受信

対象: V01、VR入力。[vrchat-osc.md](vrchat-osc.md) を参照。

1. Windows PC上のVRChatとQuest 3のPCVR接続を用意し、版を記録する。まずPCVRのloopback経路だけを選ぶ。OSCを有効化する。
2. 共通準備のアプリを起動し、管理UI「VRで校正」で頭・手首の鮮度、「トラッキング」でOSC宛先・発見・広告状態を確認する。実際のUDP/HTTP portと選択interfaceを確認し、固定9000/9001を成功条件にしない。
3. VRChatで「Allow Sending Head and Wrist VR Tracking OSC Data」を有効化する。HOST_INFO/treeの発見、`/tracking/vrsystem/head/pose`、`leftwrist/pose`、`rightwrist/pose` の受信を確認する。
4. 頭/片手だけを順に動かす。6 FloatのXYZメートル+Euler度、軸・origin・左右対応・受信間隔/鮮度をローカル試験で記録する。HMD原点、controller由来手首、画像関節のoffsetを別々に測る。bundle時刻をHostTimeに直結しない。
5. OSCのoff/on、VRChat再起動を行い、動的portの再発見・旧宛先clear・停止を確認する。発見できない場合はエラーを記録する。loopback mDNSの可視性を理由に自動でLANへ広告を広げない。
6. H12でmdns-sdの起動時wildcard socketと指定interface以外の通信を点検する。Quest単体は別構成/別runとして当該版のCLI/APIを確認してから試す。

記録: 実HOST_INFO/port（公開時匿名化）、service可視性、3 poseの型・頻度・鮮度・単位・軸・origin/offset、再発見時間、firewall設定差、mDNSの制約。頭整列入力 `/tracking/trackers/head/*` を頭受信の代替にしない。

<a id="h06"></a>
## H06 OSCトラッカー軸・回転・割当

対象: V02、3点出力。H05の宛先発見、H07のVR校正・床/空間確認（または任意のボード校正・VR整列）、必要なVRChat FBT校正を完了する。誤差の原因を切り分けるため、最初は既知poseを生成するローカル試験driverを用いる。driverが提供されない場合は未実施とし、カメラ出力が真値であると仮定しない。

1. 腰/左足/右足だけを、同一HostTimeのposition/rotationを含むbundleで送る。アプリID1/2/3とVRChat側の実部位割当を個別に記録する。
2. 既知姿勢を基準に1点ずつ、右+X 0.10 m、上+Y 0.10 m、後+Z 0.10 mの移動を生成する（0.10 mは試験入力値）。Unity側はそれぞれ+X/+Y/−Zとなることをcaptureとアバターで確認する。逆向きも試す。
3. 基準回転から右向きyaw 90°（内部Y=−90°→Unity Y=+90°）、下向きpitch 30°（内部X=−30°→Unity X=+30°）、内部Z roll+45°（Unity Z=+45°）を独立に生成し、可視の足ローカル軸と照合する。入力値は試験値で精度実測値ではない。
4. 複合回転は `R=Ry Rx Rz`（Z→X→Y適用）に対応する既知姿勢を使用する。Euler成分の単純一致だけでなく復元rotation matrix/Quaternionの同一回転を確認する。ジンバルロック近傍も確認する。
5. 実カメラで左足/右足の持ち上げ、前後歩行、左右回転、足首pitch/rollをゆっくり行う。鏡像・左右混同・床offset・二重head整列・アバターoffsetを切り分ける。
6. 1点をLostとして送信を止め、VRChat IKの実挙動、残り2点の継続、通知、復帰時のFBT再校正要否を記録する。無期限に正常姿勢を保持しない。

記録: 既知入力、OSCアドレス/型/単位・変換結果、実割当、FBT校正条件、実際の軸/回転、Lost挙動、60/90 Hzの実間隔。目視だけでA01/A02の精度合格にしない。

<a id="h07"></a>
## H07 校正・実空間精度・人物取り違え

対象: A01–A03、F02/F05。H01/H02またはH04を先に完了する。

### 印刷不要の既定経路

1. 固定2–4カメラで全身・足部が見えるようにし、H05のOSC頭・左右手首受信を確認する。「VRで校正」で稼働中のカメラをまとめて収集する。安全な範囲で手の画像内範囲、前後距離、多軸の手首回転を変え、頭と両耳を観測できるようにする。カメラ別の頭/左/右標本数・期間・hintを確認する。単調な往復だけで合格と推定しない。
2. 「収集を終える」操作でsolvingへ進み、計算中も管理UI・撮影が応答することを確認する。reviewは`report.passed`時だけであることを確認し、confidence・失敗ゲート・学習に使わない時間の再投影中央値/p95・lag等を記録する。合格結果を採用して初めて保存され、`method=vr_anchored` / `world=vr`となり、別のボード→VR整列を要求しないことを確認する。1台は低信頼で多眼監視が成立せずOSC停止、2台も低信頼でカメラ除外検証が無いことを別runで確認する。3台以上の検証も独立した実空間の真値ではない。
3. 採用後、両足を2台以上へ映して静止し、床がpendingからreadyになることを確認する。左右各足の踵/つま先の低い側10パーセンタイルの平均・2秒/20標本以上が設計条件。確定前の片足遮蔽・1台のみ・動作中では不足理由とOSC停止を確認する。確定後は歩行・足遮蔽中も床高を保持し、空間監視は継続することを確認する。既知の床高を`floor/manual`で入力した別runでは高さだけが上書きされ、VR空間確認は省略されないことを確認する。VR原点を床y=0と決めつけない。
4. VR空間のpending→confirmed（生の多眼耳中点/手首とVR機器offset適用点の差8cm未満が1秒）の確認後に出力できることを確認する。VR再センター等で差15cm超が1秒続いたとき再校正要求・OSC停止を確認する。VR/画像の必要観測が300msを超えて古いときも出力を止めること。保存profileからの再起動直後もpendingから始まり、古い確認済み状態で送らないことを確認する。閾値付近の挙動は実測し、設計値を測定値にしない。
5. 校正なしのカメラ追加、異なるsolveのVRプロファイル、ボード床世界との混在、epoch変更、構成変更を試し、誤った世界で融合/出力しないことを確認する。未固定focus/exposure/WBは制約表示・監視を確認する。収集中止・観測不足・上限到達・solve不合格・採用前再起動も別runにし、未採用結果を有効化しないことを確認する。

### 任意: ボードを使う精密校正・比較経路

1. 「精度を上げる（任意）: ボードを使う」でChArUco定義を保存し、SVGを100%・拡大縮小なしで印刷する。既定7×5・マス40mmは全幅280mmなので余白も含め用紙に収まるか確認する。小さい用紙なら印刷前に定義を変更する。マスとマーカーを実測して定義を更新し、硬い平面に貼る。
2. カメラごとにボードの位置・傾き・距離を変えて内部校正し、fit/validation・coverage・品質ゲートを確認する。同じdevice/lens/解像度/crop/focusの内部校正を次のVR校正で固定値として利用する比較runを行う。構成不一致を同じ内部校正として再利用しない。
3. 従来のボード世界経路も別runで確認する。「床に置いて次へ」で全カメラの同じ床位置・向きに表を上にして置き、静止観測後に完了する。独立holdoutの中央値/p95と保存を確認する。USBはPC、電話は端末内で角点検出し、そのカメラをfusionから外す。床worldは`(board.x, -board.z, board.y)`、+Y上・床y=0、原点はボード外角。水平・寸法・静止を利用者が確認する。
4. ボード世界経路だけで、実測tip offset・非共線fit点・独立検証点を使う接触VR整列を行う。VR世界profileと混在させない。これはVR校正への床高だけの自動上書きとは別の経路。以下の独立精度試験で、印刷不要経路との条件・欠測率をそろえて比較する。改善は実測後に報告する。
5. VR世界でボード床高を使う別runでは、同じプロセスで床ボード校正を受理した同一カメラを、構成を変えずにVR校正する。`POST /api/admin/floor/board`でカメラkeyを指定し、source=boardと高さを確認する。上方向の差5°超や構成不一致を拒否し、VR空間監視は省略しないこと。VRプロファイル保存後の再起動ではボード参照が復元されず、再取得が必要な現在の制約も確認する。manual設定があればmanualを優先する。

### 共通の独立精度試験

1. 独立した校正済み測定系または既知の位置・回転治具を用意し、基準誤差・装着offset・時計対応を記録する。同じカメラの再投影、校正に使ったVR姿勢との整合性、root-relative MPJPE、フレームごとのProcrustesを絶対3D精度としない。基準がなければ精度は未測定とする。採用したカメラ姿勢・メートルscaleをrun中固定し、アバターFBT校正も別記録する。
2. 静止、歩行、足上げ、方向転換、足pitch/roll、しゃがみ/座位、背面、部分遮蔽を別区間で取得する。各部位の有効率・欠測・monocular/predictedを分け、良好frameだけ選んで欠測を隠さない。単眼/未校正/完全遮蔽に多眼目標を適用しない。
3. 腰・両足の位置誤差 `||p−p_ref||`、足の相対Quaternion最短回転角を計算する。設計目標は位置平均40 mm/p95 80 mm以下、回転平均10°/p95 20°以下。
4. 静止足の区間中心からの距離p95を計算する（目標10 mm以下）。実際に静止接地した10秒の水平軌跡の最大2点間距離を計算する（目標20 mm以下）。前後の小移動/持上げに追随するか確認し、凍結で数値を満たさない。
5. cameraをわずかに移動、追加/削除、片足遮蔽、左右交換相当、時刻品質低下を順に試し、quality gateで除外/再校正することを確認する。別人の出入り・交差は安全な非VR状態で試し、曖昧なら停止/通知する。外観ReID未対応の限界を記録する。

キャンセル・観測不足・異なるboard ID・古いepoch・未固定focusも試す。未固定条件は制約表示と厳しい再校正監視を確認し、品質ゲートを緩めない。開発者用JSON importを使う場合は取得方法と座標基底を記録し、Python既存基底を床ボード基底と混在させない。OpenCV数値照合は別途実施する。

記録: 使用経路、VR校正confidence/failed gates/lag、床source/height/標本数・理由、VR空間確認/停止時間、任意ボードの実測寸法・coverage/fit/validation、再投影品質、カメラ幾何/時計の品質、独立基準と不確実性、固定整列、区間別標本数・位置/回転の平均/p95・ジッター/滑り・欠測率・品質/モード。`±2 cm`等の区間精度を被覆率検証なしで表示しない。通常ログ・公開レポートに座標/機器offset/生観測を含めない。

<a id="h08"></a>
## H08 2時間運転

対象: L01/L02。USB2台、USB+phone、phone2台、phone4台を別runで評価する。実機8台は拡張試験、合成32入力とは区別する。

1. H07の校正とH09の基準測定を完了し、VRChat同時実行で通常の運用設定を固定する。開始時のメモリ、GPU/CPU負荷、温度、fps、frame time、時計/校正残差を記録する。
2. 2時間を連続運転する（設計評価時間）。1分間隔の安全な数値集計、15分ごとの同じ静止/歩行区間を記録する（間隔は手順値）。利用者は適宜休憩し、非表示/lock時の電話停止を仕様通り扱う。
3. 切断/再参加は安定運転runと分けて追加runにする。モデルcompile/cache、低電池/熱、推論率調整、VRChat負荷を記録する。
4. 終了後、camera/phone track解放、socket停止、メモリ/一時file/cache/store/logを点検する。校正driftを同じ独立基準で再測定する。

合格目標: 2時間でcrash・単調なメモリ増加なし。開始/終了値だけでなくwarm-up後の時系列trendと回収を確認する。発熱・fps低下・校正driftの値も報告し、未定の許容値を捏造しない。中断は理由・実運転時間を記録し完走としない。

<a id="h09"></a>
## H09 遅延・fusion・VRChat負荷

対象: A04/A05/V04。

1. 撮影→OSCは「画像が表す物理露光時刻→UDP送信完了」、表示遅延は「物理動作→VRChat描画/Quest表示」と別定義にする。全stageの始終点を同じHostTimeに写す。時刻種別、時計写像、未知遅延、不確実性を保存する。
2. USB Driver/QPC、PWA RVFC captureTime/Sensor表示の時刻が物理露光を近似するか、ハードウェア同期した光刺激/独立timer等で検証する。ラベルだけを露光保証としない。同期光源をframeで読み取る試験driverが必要ならローカル診断として準備する。未提供なら撮影E2Eは未測定。
3. 露光を検証できたframeごとにOSC送信完了との差を計算する。30 ms等の予測時刻を露光時刻へ置き換えない。露光不明時はDriver/Presentation/Arrivalからのpipeline区間として報告し、PC p95 60 ms（改善40 ms）、PWA p95 100 ms（改善70 ms）の達成と記載しない。
4. capture待ち、前処理、推論、network、fusion、OSC送信を個別測定し、E2Eは同一frameの実差分で求める。stage別p95の足し算はしない。4カメラ/1人fusionは観測投入等を除くstepのp95目標3 ms。diagnosticsの対数histogram分位点は概算なので、厳密な閾値付近はローカル診断標本で確認する。
5. 60/90 Hz出力interval、実観測fps・drop/queue/鮮度を測る。90 Hz送信を90 fps撮影と呼ばない。
6. 高速度撮影で実動作とアバター表示を同時に撮り、物理イベント→表示の差を測る。撮影fps、frame量子化/表示更新/転送/観測位置の誤差を記録する。Quest表示を測れずPC鏡像だけならその範囲を明示する。診断録画は明示選択・ローカル保存・削除する。
7. VRChatの同一シーン/アバター/解像度/更新率で、FBTなし→あり→なしを同じ長さ・warm-up条件で比較する。まずFBTなしが目標fpsを満たすこと。p95 frame time増加率 `(p95_on / p95_off − 1) × 100` の設計目標は10%以内。GPU推論・preview・無線転送の条件も固定する。

記録: 標本数、各定義、mean/p50/p95、clock/露光検証方法・不確実性、実EP、出力/観測fps、欠測、frame time比較、利用した表示面。平均だけを合格指標にしない。

<a id="h10"></a>
## H10 復帰・原点・VRChat互換

対象: F01/F06/V03。

1. 校正済み既知配置でUSB/phone/Wi-Fiを一つずつ止め、degraded/lost/送信停止/通知を確認する。GPU停止は診断driverの入力停止で模擬する試験と、実推論worker障害試験を別記録にする。
2. 同じ配置で回復し、観測回復→良好出力の時間を測る。設計目標1秒以内。session/epoch/時計/設定の再検証を省略しない。新規校正が必要な場合は別ケースとして時間を記録する。
3. VRChat再起動、OSC off/on、アバター変更、身長/scale変更を順に行う。動的port再発見、古い宛先破棄、FBT校正/部位割当の再案内を確認する。
4. playspace recenter・Quest再ローカライズを安全に行い、頭/手首のorigin変化を確認する。既定のVR校正はVR空間監視で再校正要求を表示しOSCを止め、再校正・床/空間確認後に復帰することを確認する。古いoriginで正常送信しない。任意ボード経路では手動VR再整列を別に記録する。
5. cameraを動かして再接続する。以前の校正をそのまま使わず除外/新校正/独立品質検証後に復帰することを確認する。緊急停止でPCカメラ・OSCを止め、phone trackは電話側でも停止する。

記録: 検出/停止/回復時間、新旧session/epoch/clock、quality/mode、旧port送信有無、再校正の要否と操作、残りcameraの継続、VRChat Lost時の実IK。

<a id="h-svr"></a>
## H-SVR SteamVRモード（実験的・未検証）

対象は [SteamVRモード](steamvr.md) の登録・校正・追跡・復帰。SteamVRランタイム、HMDと両コントローラー、
共通準備を終えた固定カメラを使う。SteamVRの版とHMD・コントローラーのドライバー構成を匿名化して記録する。

```powershell
cargo build -p mocap-desktop -p mocap-steamvr-driver --release --locked --offline
.\target\release\tc-mocap.exe --open
```

1. `driver_tc_mocap.dll` が `tc-mocap.exe` と同じディレクトリにあることを確認する。SteamVRを終了して、管理UIの
   「設定 → 追跡 → SteamVR」で「SteamVRで使う（実験的）」を有効にし、「ドライバーを登録」を押す。
   `installed` と `registered` が `true` になり、SteamVRを起動または再起動すると `driver_connected` が `true` になることを確認する。
2. SteamVRで仮想トラッカー3台が表示されることを確認する。「Manage Trackers」を開き、`tc_mocap_hip`、
   `tc_mocap_left_foot`、`tc_mocap_right_foot` が腰・左足・右足にそれぞれ対応するか確認する。
   実際の設定名と初期割当、手動変更が必要だった場合はその内容を記録する。
3. 管理UIで「VRで校正」を開き、HMD・両コントローラーが追跡される状態で両耳と両手首を映して収集する。
   `device_age_ms` の頭・左右に有効値があることを確認し、検証に合格した校正を採用する。床とVR空間の確認を待つ。
   OSC経路から切り替えた場合は旧VR校正のまま送信を始めず、再校正を案内することを確認する。
4. `sending = true` を確認し、SteamVR内で腰と両足が静止・足踏み・左右旋回について来るか確認する。
   左右、上下、前後、向きをそれぞれ記録する。「ドライバーの詳細」にあるエコー誤差 `echo_error_mm` を静止時と運動時に記録し、
   不一致や欠測があれば停止理由も記録する。エコーの値と、HMD・両手に対する腰・両足の見かけのずれは別々に判定する。
5. VRChatでは「OSCトラッカー」を使わず、通常のFBTキャリブレーションを行い、腰と両足の割当と動きを確認する。
   `osc.sending = false` と `osc.disabled_reason = "steamvr_mode"` を確認する。別runで他のSteamVR対応アプリにも
   3台が見え、期待した役割で動くか確認する。
6. リセンターとルームセットアップ変更を別々に試す。raw空間や機器間の相対位置が変化したか記録する。
   空間監視が不一致を検出したときは出力が停止し、必要な再校正・床・VR空間確認を経て復帰することを確認する。
   古い校正のまま位置ずれを伴う送信が続いた場合は問題として記録する。緊急停止でSteamVR出力も止まることを確認する。
7. アプリを開いたままSteamVRを終了し、ドライバー切断で送信が止まることを確認する。再起動後は再接続と出力条件を
   確認し、3つの役割と姿勢が復帰するか記録する。実行中に「登録解除」を試し、HTTP 409と終了を促す案内を確認する。
8. SteamVRを終了して「ドライバーの詳細 → 登録解除」を選び、確認する。パッケージと登録の削除を管理状態で確認する。
   SteamVRを起動し直し、3台の仮想トラッカーが消えたことを確認する。OSCへ戻す場合はSteamVRモードをオフにし、
   選択されたVR入力で再校正する。

デモは合成トラッカーの表示確認に使える。実機の精度、異なるドライバー間の座標の一致、実アプリとの互換性は上の手順で確認する。

<a id="h11"></a>
## H11 mistlib・認証link・実経路試験

[ADR 0008](decisions/0008-mistlib-only-transport.md)によりmistlibのみを採用する。経路・保存制御の制約は残る。公開relay・実LAN・selected ICE pair・長時間運転は未検証。

1. 上流revとnative/WASM版・SHAを固定し、join前の設定readbackで `iceServers: []`、hopCount 0、容量0、接続/メッセージ上限、Nostr namespace/TTLを確認する。撮影前にカメラなし・合成payloadで試す。容量0やhop0だけを保存/転送完全OFFの証明にしない。
2. 公開Nostr relayとrelay-list取得を許可して接続し、signalingのroom/peer ID・SDP/候補・時刻メタデータが公開され得ることを確認する。アプリケーションpayloadは認証済み暗号recordでWebRTCへ送り、relayや静的ホストへ送らない。
3. 第3の試験peer、盗用room、偽ID、未知鍵、失効鍵、replayを試し、認証・PC承認を通らない観測がアプリへ届かないことを確認する。link認証前にHello/校正/関節を受け入れない。
4. selected ICE pair、実IP/NIC、routeをネットワーク計測で確認する。host候補でも公開IPv6/VPN/別NICを含み得る。mistlibが実pairを提供しなければ観測不足を記録し、unknownをdirectへ置き換えない。既知の経路制御不足は合格としない。
5. 一時store/OPFS/KV/metadata/既存block応答、切断競合時の転送、queue、shutdown後のworker/socket残留を確認する。単体/ローカル2process試験と公開relay試験の結果を区別する。
6. relay/DNS停止、WAN遮断、Wi-Fi切断/復帰・ICE restartを個別runにする。新規接続が成立しない場合はlinkエラーを表示し、adminは応答、別トランスポートへのfallbackなしを確認する。既存直接接続が維持されるかは測定する。
7. 最後に明示同意付きカメラで配送鮮度/有限queue/遅延・復帰を測る。違反が見つかったrunは出力を止め、条件・阻害要因・残課題を記録する。

記録: 静的証拠/単体/ローカル統合/実測を分けた結果、実経路、socket/interface、認証拒否、保存差分、queue/遅延。秘密・完全SDPは通常ログや公開報告へ含めない。

<a id="h12"></a>
## H12 プライバシーpacket capture

対象: C02–C05、実ネットワーク監査。利用者が管理する試験LANだけで実施する。

1. 検査対象のdist/JS/WASM/DLL/重みの版・SHAを固定し静的監査を実行する。PC・電話・gatewayの対応時刻、全interface（loopback、LAN、IPv6、VPN、仮想NIC）、route、socket/processを記録する。capture filterでWAN/IPv6/DNSを除外しない。
2. PCのpacket capture、電話上の採取またはLANミラー/AP側採取、可能ならgatewayのLAN/WAN両側採取を開始する。電話のVPN型captureは経路を変えるので、その有無を別runとする。gateway/電話capture不能なら観測範囲の不足を明記する。
3. WAN有効のまま、起動前のOS/browser基準通信を採取後、cold start→公開PWA資産取得→Nostr signaling→QR/SASペアリング→撮影/推論→アプリ内校正→停止を実行する。MediaPipeの60秒周期を複数回越える10分以上を採取する（手順値）。全DNS query、外向き接続試行、remote endpoint、HTTPS資産/relay-list・Nostr WSS・WebRTC・mDNS/OSCをprocess/runの時刻と照合する。
4. PWA資産を読み込み直接接続を確立した後、WANを遮断しLANを保持して動作を測る。別runでWAN遮断状態から再起動し、Nostr signaling不通による新規接続失敗が表示されることを確認する。公開PWA未cache時の読み込み失敗とも区別する。モデル不在/不正・カメラ権限拒否・推論失敗は別runで試し、外部モデル取得やデータrelay fallbackがないことを確認する。WAN遮断時の失敗を無条件オフライン起動成功へ置き換えない。
5. DNS失敗・試験LAN内の偽応答・Host/Origin不一致を試す。管理APIへLAN側から接続できず、loopback上のHost/Origin違反・悪意のあるcross-origin操作が拒否されることを確認する。WebRTC実宛先のLAN限定はH11で実測し、実装が再検証済みと推定しない。
6. IPv6 global/ULA/link-local、IPv4-mapped IPv6、VPNのon/off、複数NIC、Wi-Fi切断/復帰、電話のモバイル回線移行、PC再起動を個別runにする。選択interface以外のsocket/packet、旧endpoint送信、session/epoch/時計の再検証、停止/エラーを記録する。
7. mDNS広告/browseの**起動前から**全NICで採取する。wildcard bindと起動後の制限、multicast scope、OSCQueryで得たIP/portを確認する。OSCは未認証なので偽広告/packet拒否の範囲も記録する。現行mdns-sdの厳密bind条件は未解決のまま合格にしない。
8. 停止後、通常ログ・例外・秘密storeのACL・配信tree・browser cache/IndexedDB・合成profile残存を点検する。録画/動作ログが既定で生成されず、画像/座標/招待/SDP/私有鍵の通常ログ流出がないことを確認する。端末失効と電話鍵の削除はH03で行い、校正プロファイルは管理UIで削除する。
9. PC/電話/gatewayの時刻・宛先・件数を照合し、依存SDK/runtimeを含む本製品由来WAN試行の有無を判定する。VRChat/OS/browser自身の通信は別に記録し、由来不明を無視しない。WebRTCのhost候補間connectivity-check用STUN Bindingと公開STUNサーバ利用は、実宛先で区別する。
10. captureと診断fileはローカル保管・アクセス制限・期限後削除とし、公開結果は匿名化した条件と集計/合否/未解決事項だけにする。鍵の配布や通常ログへの秘密出力で暗号を迂回しない。

合格: 公開静的ホストへの資産取得とNostr signaling/relay-listだけが許可された外部通信で、映像・関節・校正payloadのWAN送信、STUN/TURNサーバ、外部データrelay、分析/クラッシュ送信がない。DNS/IPv6/VPN/再接続/依存失敗経路・ログ/保存も確認する。WAN断で新規linkが成立しない場合は明示エラーとfallbackなしを合格条件とし、完全オフラインの電話接続を要求しない。欠けた採取範囲や既知の不成立を「外部送信0」と置き換えない。現在は全項目未実施。

## VRなしの身体基準校正（追加手順・未検証）

実カメラ・実人体検出・入力身長・床・重力・VRMでの動作精度は未検証。以下は試験手順であり合格結果ではない。

1. VR/VRChatを起動せず、2台、次に3〜4台の固定カメラを配置。全カメラに同じ1人の両耳から足先まで映す。
2. 「VRなしで校正」を選び実測身長をcmで入力。90未満/230超と単眼の開始が明確に拒否されることを確認。
3. 3秒直立し、20〜30秒歩いて腕を回す。各カメラの有効観測数・範囲・案内が更新されることを確認。
4. 終了して計算。failed時は理由を記録し、無理に採用しない。失敗結果を3Dへ導入しないことを確認。キャンセル/再試行も確認。
5. 合格した場合だけ採用し、preview.world=body_floor、floor_y=0、OSC停止理由vr_not_availableを確認。
   外部の実寸基準と床を使い、スケール・足接地・上下・正面・左右を評価。再投影だけを実寸精度と解釈しない。
6. 3DプレビューとローカルVRMで静止/歩行/腕/しゃがみ/遮蔽を確認。VR入力がなくても融合と表示が続くことを確認。
7. VRChatの頭/両手首入力を開始。整列前はalignment_requiredでOSC停止を維持。
   既存接触整列または実験的自動整列を行い、品質合格後にだけbody_floor→VRの変換とOSC出力を確認。
8. カメラ変更・切断・時刻変化で収集中の校正が失敗し、旧結果を採用できないことを確認。
   再起動後のprofile再利用と、別solve/board_floor/vrとの混在拒否も確認。

合成の導線確認: `tc-mocap --demo --demo-no-vr --no-open --no-download`。
これは実機検証や精度測定の代用ではない。デモでも校正ゲートが不合格になり得る。
