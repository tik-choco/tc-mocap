# 観測プロトコル v1

正本は `crates/protocol/proto/mocap/v1/mocap.proto`。
通信は protobuf バイナリの `mocap.v1.Envelope` 単位とし、`protocol_version = 1` を使う。
JSON は設定・診断・golden の読解用であり、観測の通信形式には使わない。
ビルドは protox で FileDescriptorSet を生成し、prost-build に渡す。protoc は不要。

## メッセージ

| 種別 | 内容 |
|---|---|
| Hello | 対応版の範囲、device/session ID、処理モード、アプリ版 |
| Capabilities | モデル一覧、端末機能、カメラ数 |
| TimeSync | round ID、device clock ID、ホスト送信と端末受信・送信の3時刻。第4時刻はホスト受信時に別途取得 |
| CameraDescriptor | camera index/epoch、実画像寸法、fps、向き、プレビュー鏡像、ロック状態、intrinsics revision |
| CalibrationObservation | camera/epoch/sequence、source clock、フレーム時刻、ボードID、コーナー |
| Pose2DFrame | session/camera/epoch/sequence、モデル/schema/revision、人物track、端末時刻、画像とAffine2D、関節、任意品質 |
| Health | capture/inference fps、queue depth、任意battery/thermal、表示とtrack状態 |
| Goodbye | 終了理由 |
| CalibrationControl | ホストから端末へ送る検出開始/停止、camera/epoch、ボード寸法、観測頻度上限 |
| CalibrationFeedback | ホストから端末へ送る校正段階、被覆率、fit/validation view数、ヒント、検出角点数 |

`device_id` は Hello の自己申告だけでは認証できない。送受信相手の認証済みIDと照合する。
Helloの非ゼロ `session_id` は接続ごとに端末が生成し、device IDとは独立する。同じ接続でHelloを再送しない。
ホストはその値を保持し、以後のPoseを照合する。再接続時には新しいHelloを必要とし、旧接続のPoseを拒否する。
ホスト内の遅着観測除外用session epochは別に管理し、wireのsession IDで上書きしない。
Pose の session ID、camera index/epoch、source clock、intrinsics revision も呼出側で現在の登録状態と照合する。
`keypoints_only` を既定とし、`lan_video` は端末側の明示同意を別途確認する。
本クレートは通信・認証・録画・ログ送信を行わない。

## 検証順序とAPI

1. 通信層で認証と受信サイズ上限を確認する。未認証データは推論・校正へ渡さない。
2. 認証済み接続全体の `RateGuard` をホストの単調な受信時刻で実行する。無効なメッセージも課金し、巨大データは通信層で先に拒否する。stream ごとの追加 bucket も利用できる。遠隔端末が送る時刻で補充しない。
3. `decode_envelope` で **decode前** に64 KiB制限、decode後に版とbody有無を確認する。
4. `validate_envelope` または種別ごとの `validate_*` で値を検証する。校正観測には該当camera/epochに登録済みの `ImageSize` を渡す。寸法が得られない観測は拒否する。
5. 現在のsession・camera・epoch・clockを照合し、sequence/stale判定と時刻ジャンプ判定を行う。合格した観測だけを時間同期・校正・推論へ渡す。

`decode_envelope` / `encode_envelope` はサイズとEnvelope構造だけを保証する。
body の型検証を省略して受信した `pb` を利用しない。送信側も型検証を実行する。
`ValidatedMessage` が全10種を表し、Pose以外の検証結果は `as_pb()` / `into_pb()` で検証済みフィールドを参照できる。
`ValidatedPose2DFrame` は `Vec<mocap_core::Observation2D>` とデバイス時計の時刻・clock IDを保持する。
ホスト時刻への写像、露光時刻の推定、許容観測経過時間の判定は時間同期・受信側の責務。

## 値と資源の制限

| 対象 | 規則 |
|---|---|
| Envelope | エンコード済み64 × 1024 byte以下、版1のみ、body必須。破損protobufは拒否 |
| joint数 | 64以下。その後に未知ID・重複IDを拒否するため、現在有効なのはcoreの25種以下 |
| ID文字列 | model/schema/revision/board IDは空でなくUTF-8で64 byte以下 |
| その他の文字列 | app versionは64 byte以下、reasonは256 byte以下。facingは64 byte以下かつ `""` / `environment` / `user` / `external` |
| Capabilities | モデル数64以下、各モデルIDは上記制限。max camerasは1〜64 |
| コーナー | 512以下、ID重複なし。空配列は観測なしとして許可し、校正の成立条件は校正側が判断 |
| 画像寸法 | 幅・高さとも16〜8192 pixel |
| 実数 | 全て有限。NaN・正負Infinityを拒否。fpsはcamera descriptorで正、healthで非負。blurは非負 |
| score / visibility / battery | [0, 1]。上下に1e-6の丸め誤差を許容し、検証結果を[0, 1]にclamp |
| u / v | 各画像寸法Dに対して閉区間 `[-0.5D, 1.5D]`。校正コーナーにも適用 |
| enum | 未知の数値は拒否。mode/orientationのUNSPECIFIEDは拒否。TimestampKindのUNKNOWNは品質情報として許可 |
| Pose crop_to_image | Affine2D必須、6係数すべて有限。画像座標へ戻した関節にこの変換を再適用しない |
| TimeSync | 同一端末時計でdevice send >= device receive。host/deviceを直接比較しない |

mocap-linkでは暗号化recordの上限も適用されるため、実際のprotobuf payload上限は65,510 byte。
認証・暗号化・配送種別は [link-protocol.md](link-protocol.md) に従う。

画像座標は歪みを含む、校正対象画像の非ミラーpixel座標。preview mirrored は表示だけに適用する。
未検出関節は配列に含めない。visibility / blur / battery / thermal の不明値は省略し、0やfalseを捏造しない。
score はモデルの生スコアであり、校正済み確率ではない。
エラー文字列には座標、受信reason、モデルID等の入力内容を埋め込まない。
検証済み構造体を通常ログへDebug出力しない。

## sequence・頻度・時刻

`SequenceGuard` は認証済みsessionかつメッセージ系列ごとに保持する。
camera indexごとに現在のepochとsequence最大値を記録し、同じepochで増加しないsequenceを拒否する。
増加するepochではsequenceを再開でき、`EpochChanged { previous_epoch }` を返す。
古いepochへの逆行は拒否し、遅着した旧観測で校正状態を巻き戻さない。
1 guard最大64 camera。epoch/sequenceはwrapさせず、使い切ったら新しい認証済みsessionを確立する。
再接続時はguardを破棄またはresetし、camera/clock/校正を再検証する。
Poseと校正のsequence系列が別ならguardも分ける。

`RateGuard` は1 streamのtoken bucketで、既定120 message/s、burst 120。
正のrate/burstを設定できる。補充量はburstまでで、ホスト時刻の逆行も拒否する。
bucketの作成数は認証済み登録streamに制限する。受信した任意のIDごとに無制限に生成しない。

`TimeJumpGuard` はcamera/epoch/source clock/メッセージ系列ごとに保持する。
既定で前回合格時刻より後退、または5秒を超える前進を拒否する。等値と5秒ちょうどは許可する。
閾値は正のns値で設定でき、64-bit端の差分もオーバーフローさせない。
拒否時は前回合格時刻を維持する。新しいsession/epoch/clockの検証後だけresetする。
長い停止後は再同期と再登録で復帰する。壁時計との一致や撮影時刻の正しさをこのguardだけでは保証しない。
複数guardの状態更新は呼出側が処理順を管理する。後段で拒否したsequenceを再送で復活させる必要はない。

## 互換性

v1ではEnvelope版1のみ受け付ける。Helloは正のmin <= maxかつその範囲に1を含む必要がある。
protobufの未知フィールドはdecode時に読み飛ばす。既存タグの意味・型を変更せず、削除したタグを再利用しない。
未知のbodyのみのEnvelopeはbodyなしとして拒否し、未知enumも推測せず拒否する。
異なるメジャー版、単位、関節意味、鏡像・時計規約は無言で変換せず、接続失敗として扱う。
prostで再エンコードする際は未知フィールドを保存しないため、未知フィールド保持を要する中継用途には使わない。

## JavaScriptの64-bit整数

`uint64` / `sint64` は **BigInt** で扱う。device/session/clock ID、sequence、ns時刻も対象。
decode時にNumberを経由してからBigIntへ変換しない。選択するprotobuf実装も64-bit保持を必須とする。
`sint64` はZigZagを用い、負値を符号なし値と混同しない。
必要に応じて時計原点からの差をBigIntで計算し、安全整数範囲を確認してから表示用Numberへ変換する。
JSONへ出す64-bit整数は符号付き/なしとも10進文字列にし、`BigInt(decimalString)` で復元する。
optional の欠如はJSONのgoldenでは `null`。proto3の通常scalarの未送信は既定値になる。

## goldenと再現

`crates/protocol/golden/<name>.bin` はEnvelope全体。対応する `.json` は既定値も含む期待decoded値を記載する。
enumは.protoの数値を記載し、64-bit整数は全て10進文字列。
端末から送る8種に加えPoseとHealthのoptionalなしを含む10組。
ホストから送るCalibrationControl/FeedbackはRust検証テストとRust↔PWA相互運用試験で確認する。
負のsint64、正負の2^53超ns値、u64最大値、Affine2D、optional float/boolの有無を含む。
Healthの `thermal_throttled = false` が存在する場合と欠如する場合を区別する。

```powershell
$env:UPDATE_GOLDEN = '1'
cargo test -p mocap-protocol --test golden --offline --locked
Remove-Item Env:UPDATE_GOLDEN
cargo test -p mocap-protocol --offline --locked
cargo fmt -p mocap-protocol
cargo clippy -p mocap-protocol --all-targets --offline --locked -- -D warnings
```

## 帯域の計算例（実測ではない）

帯域計算の例：33関節 × 16 byte + ヘッダー128 byte = 656 byte/frame。
60 fpsなら39,360 byte/s、314,880 bit/s ≈ 0.315 Mbit/s。
これは単純なアプリpayloadの計算であり、現行schemaの関節数・protobufの実サイズや、
暗号化・ネットワークヘッダー・再送を含む実測帯域ではない。
Rust↔TypeScriptの暗号化record・protobuf相互運用は合成試験済み。
カメラ、実スマホPWA、通信経路、実機fps・遅延・帯域は未検証。
