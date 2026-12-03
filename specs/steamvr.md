# SteamVRモード（実験的）

WindowsのデスクトップアプリとSteamVR内のOpenVRドライバーを、IPv4ループバックUDPで接続する。
ドライバーはHMDと左右コントローラーの姿勢をアプリへ返す。アプリはVR校正・空間監視・VR整列にその姿勢を使い、
融合した腰・左足・右足の姿勢をドライバーへ送る。SteamVRはその3点を仮想トラッカーとして公開する。
利用者は管理UIでこのモードを選択できる。既定のVR入力は `vrchat_osc`。SteamVRモード中はVRChatへのOSCトラッカー送信を停止する。
VMCは従来どおり独立して選択できる。Quest単体へのVRChatトラッカー出力はOSCを使う。

## 座標系

姿勢はメートル単位の右手系で、+Xが右、+Yが上、+Zが後方。回転は単位クォータニオン `[x, y, z, w]`。
軸と単位は [内部座標](conventions.md#座標) に一致するため変換は恒等。入力は `GetRawTrackedDevicePoses` が返す
各機器のraw追跡空間を使う。出力の `qWorldFromDriverRotation` は単位回転、`vecWorldFromDriverTranslation` はゼロとする。
校正・整列は入力と出力が同じraw空間として扱えることを前提にする。この前提の検証は実機で行う。

## ワイヤー形式

仕様の定義は [`crates/steamvr-link/src/lib.rs`](../crates/steamvr-link/src/lib.rs)。1データグラムに1メッセージを格納する。
既定の待受はドライバーが `127.0.0.1:39570`、アプリが `127.0.0.1:39571`。整数と浮動小数点数はリトルエンディアン。
共通ヘッダーは `TCVR`・プロトコル版・種別・要素数・セッションID・シーケンス番号で20バイト。

| 方向 | メッセージ | 内容 |
|---|---|---|
| アプリ → ドライバー | `TrackerFrame`（種別1） | トラッカーのスロット、品質、姿勢の有効フラグと位置・回転 |
| ドライバー → アプリ | `DeviceFrame`（種別2） | `ack_session`、ドライバー版、ドライバーの単調時刻、頭・左右コントローラーと仮想トラッカーのエコー |

姿勢要素は32バイト（スロット・有効フラグ・品質・予約バイト、位置3要素・回転4要素の `f32`）。
`DeviceFrame` の頭・左手・右手はスロット0〜2。エコーは `16 + tracker slot`。
欠測の要素は無効フラグで伝える。`SequenceGuard` は同じセッション内の重複・逆順を除く。
`driver_time_ns` はドライバーの単調時計で、アプリの時計と直接比較しない。

## パッケージと登録

デスクトップの実行ファイルと同じ場所の `driver_tc_mocap.dll` を使い、`<data_dir>/steamvr/tc_mocap/` に配置する。

```text
driver.vrdrivermanifest
bin/win64/driver_tc_mocap.dll
resources/settings/default.vrsettings
resources/input/tc_mocap_tracker_profile.json
```

マニフェストは `name: "tc_mocap"`、`alwaysActivate: true`、`directory: ""`。
`default.vrsettings` は `driver_tc_mocap` セクションに `driver_port` と `app_port` を持ち、アプリが有効設定から生成する。
マニフェストと入力プロファイルの原本は `crates/steamvr-driver/package/` にある。

管理UIの「ドライバーを登録」は一時ディレクトリ経由でパッケージを配置し、検出したランタイム内の
`bin/win64/vrpathreg.exe adddriver <install dir>` を呼ぶ。登録後にSteamVRを再起動する。
「登録解除」は `vrpathreg.exe removedriver <install dir>` を実行して配置ファイルを削除する。
DLLの変更や登録解除を行う場合はSteamVRを終了してから実行する。

### トラッカーの部位割当

| スロット | シリアル | `Prop_ControllerType_String` | SteamVRの役割 |
|---|---|---|---|
| 0 `Hip` | `tc_mocap_hip` | `vive_tracker_waist` | `TrackerRole_Waist` |
| 1 `LeftFoot` | `tc_mocap_left_foot` | `vive_tracker_left_foot` | `TrackerRole_LeftFoot` |
| 2 `RightFoot` | `tc_mocap_right_foot` | `vive_tracker_right_foot` | `TrackerRole_RightFoot` |

役割はSteamVR設定の `trackers` セクションにキー `/devices/tc_mocap/<serial>` で設定する。
SteamVRの「Manage Trackers」で部位を確認する。VRChatではSteamVRのトラッカーを使って通常のFBTキャリブレーションを行う。

## 停止理由

`status.steamvr.disabled_reason` は次の優先順で最初に該当する理由を返す。送信中は `null`（既定60 Hz）。
管理APIの詳細は [SteamVR管理API](admin-api.md#steamvrモード実験的) を参照。

| コード | 送信を止める条件 |
|---|---|
| `disabled` | SteamVRモードが無効 |
| `emergency_stop` | 緊急停止中 |
| `steamvr_not_found` | SteamVRランタイムを検出できない |
| `not_installed` | ドライバーパッケージの配置を確認できない |
| `not_registered` | SteamVRへのドライバー登録を確認できない |
| `restart_required` | ドライバーの読み込みにSteamVR再起動が必要 |
| `driver_not_connected` | 有効なドライバーフレームの接続確認待ち |
| `vr_not_available` | 校正・空間確認に使うVR機器姿勢が無い |
| `recalibration_required` | VR空間の変化などにより再校正が必要 |
| `floor_required` | VR世界の床の確認が必要 |
| `vr_space_confirmation_required` | VR空間が校正と一致するか確認中 |
| `alignment_required` | ボード・身体世界からVRへの整列が必要 |
| `space_mismatch` | エコーで送信位置との不一致を検出 |
| `observations_unavailable` | 有効なカメラ観測・トラッカー姿勢が無い |

### エコー確認と限界

ドライバーはSteamVRが返した自分のトラッカー姿勢をエコーする。アプリは時刻の近い送信姿勢と突き合わせ、
比較できたトラッカーの位置差の最大値を `echo_error_mm` に出す。照合できない場合は `null`。
この値は仮想トラッカーの往復確認に使う。
中央値が50 mmを1秒超えると `space_mismatch` で有効姿勢の送信を止め、20 mm未満で解除する。
停止中はトラッカーを無効として送るためエコーが返らず、自動では解除されない。
SteamVRモードを一度オフ→オンにするか、ドライバー（SteamVR）が再起動すると再確認する。

OpenVRの文書によると、`GetRawTrackedDevicePoses` の位置・回転は各機器のドライバー固有のraw追跡空間に属する。
HMD側のworld-from-driver変換が非恒等の場合、HMDと仮想トラッカーの相対位置・向きが実際のSteamVR世界でずれる。
エコーは自分のドライバーのraw空間を比較するため、このドライバー間のずれは検出できない。
頭・両手と腰・両足の相対位置や向きは実機で照合する。現時点では未検証。
[OpenVR Driver API Documentation](https://github.com/ValveSoftware/openvr/blob/master/docs/Driver_API_Documentation.md#ivrserverdriverhost)

## プライバシーと実機確認

両側とも `127.0.0.1` だけにバインドし、送信元がループバック以外のデータグラムを破棄する。
VRChat OSCのループバック通信と同じく、認証と暗号化を持たない。同じPCの別プロセスは送信元を偽装できる。
セッションとシーケンスの検査は接続・順序の確認に用いる。管理APIには座標を含めず、エコー誤差などの状態値を返す。

SteamVRでのDLLの読み込み、実HMD・コントローラーの空間一致、トラッカー役割、動きと欠測、
リセンター・ルームセットアップ後の挙動、VRChatや他のSteamVR対応アプリとの互換性は未検証。
[H-SVR 実機試験](hardware-test-procedures.md#h-svr)
