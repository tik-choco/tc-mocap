# 管理API v2（デスクトップ ↔ 管理UI）

管理リスナーは `127.0.0.1` のみで提供する（LANへは何も公開しない。スマートフォンとの通信は
mistlib上の暗号化リンクだけ。[link-protocol.md](link-protocol.md)、ADR 0008）。

共通ガード: `Host` は `127.0.0.1:<port>` / `localhost:<port>` のみ（それ以外は421）、状態を変える
要求は `Origin` が自オリジンと一致しなければ403、`X-Mocap-Admin: 1` 必須、CORSヘッダーなし、
通常の要求本文 8 KiB 以下、`Cache-Control: no-store`。アバターの `PUT` だけは後述の上限を適用する。

通常応答には画像・関節座標・招待秘密・私有鍵を含めない。プレビューだけは以下の契約で座標を返す。
数値は単位をキー名に含める（プレビューの単位は以下に定義）。値が無い数値は
`null`（0で埋めない）。エラーは `{ "error": "<code>", "message": "<日本語の説明>" }` と HTTP 4xx/5xx。

## アバター（VRM）

アバターは利用者が選択したときだけ、PCのデータ領域に所有者専用ファイルとして保存する。
管理APIの応答だけがVRM本体とタイトルを返す例外であり、通常ログ・mistlib・外部ネットワーク・
VRChat/OSCへアバターファイルを送らない。デモでは通常の領域とは別の `<data_dir>/demo/avatar/` を使う。

- `PUT /api/admin/avatar`: `Content-Type: application/octet-stream` のVRMバイト列を受け付ける。
  上限は128 MiB、超過は413と `too_large`。GLB v2のマジック・長さと先頭JSONチャンクを検証し、
  JSONは16 MiB以下、VRM 0.xまたは1.xの拡張と有効なhipsノードを必要とする。形式不正は400と
  `not_glb` / `not_vrm` / `too_large` / `invalid_json` / `no_humanoid` のいずれかを返す。
  メディア型が不正な場合は415と `invalid_content_type` を返す。
  成功時は200と `{ "sha256": "<hex>", "size": 123, "vrm_version": "1.x",
  "title": "...", "saved_at_unix_ms": 123 }`。`title` は未指定・空の場合 `null`、
  それ以外はVRM 1.xの `meta.name` または0.xの `meta.title` の前後の空白を除き最大64文字。
  同時アップロードは1件までとし、使用中は503と `busy` を返す。
- `GET /api/admin/avatar/info`: 正常に保存されていれば `{ "present": true, ...metadata }`、
  なければ `{ "present": false }`。ファイルのサイズとSHA-256がメタデータと一致しない場合も不在として扱う。
- `GET /api/admin/avatar`: 保存済みバイト列を `model/gltf-binary` で返す。不在・破損時は404。
- `DELETE /api/admin/avatar`: 本体とメタデータを削除し204を返す。存在しない場合も204。

両ファイルは `<data_dir>/avatar/avatar.vrm` と `avatar.json` に個別に一時ファイル経由で
原子的に置換する。両方の更新の途中で中断した場合、不一致は不在として扱う。
共通のHost・管理ヘッダー・変更要求のOriginガードとno-storeを適用する。

## `GET /api/admin/status`

トップレベル `demo: boolean` は合成入力モードを示す。デモカメラの `source` は `"demo"`、
ラベルは `デモカメラ 1`〜`3`。デモでは `osc.sending=false`。

## `GET /api/admin/preview`

検出と融合の見える化用。管理画面を開いている間だけ、最大10 Hzでポーリングする。
通常管理APIと同じループバック・Host・管理ヘッダー・変更要求のOriginガードを通し、
`Cache-Control: no-store` を付ける。既定の制限はburst 240・毎秒120件で、10 Hzの1タブと
他の管理操作を収容する。画像は含めない。座標はメモリ内だけで保持し、通常ログ・保存・外部送信しない。
最後の要求から2秒以内だけ融合tick内で最大15 Hzのスナップショットを生成し、以後は生成を停止・破棄する。

```json
{
  "world": "vr", "demo": false, "age_ms": 12.3, "floor_y": 0.0,
  "joints": [{"name":"Nose","position":[0,1.6,0],"quality":"High","mode":"MultiView","views":2}],
  "head": {"rotation":[0,0,0,1],"source":"Face","quality":"High","mode":"Monocular","age_ms":20},
  "hands": {"left":{"points":[[0,1,0],null],"quality":"Low","mode":"Monocular"},"right":null},
  "trackers": [{"role":"Hip","position":[0,1,0],"rotation":[0,0,0,1],"quality":"High","rotation_quality":"High"}],
  "cameras": [{"key":"0:0","label":"Camera 0","state":"Active","weight":1.0,
    "position":[0,1.4,-3],"rotation":[0,1,0,0],"fov_deg":[67.4,41.1],"size":[1280,720]}],
  "vr": {"head":{"position":[0,1.6,0],"rotation":[0,0,0,1],"age_ms":5},"left_wrist":null,"right_wrist":null},
  "views": [{"key":"0:0","label":"Camera 0","size":[1280,720],"age_ms":20,"keypoints":[[640,100,0.9],null],"details":[[640,300,0.8],null]}],
  "truth": null,
  "provisional": null
}
```

- 例の配列は省略表示。`joints` と各viewの `keypoints` は常に `Joint::ALL` 順の25項目。
  名前はJointのvariant名。欠測位置・欠測keypointは `null`。全数値は有限値または `null`。
- `world`: `"vr"` / `"board_floor"` / `"body_floor"` / `"provisional"` / `"none"`。校正済み3Dは融合の内部世界座標
  （メートル、右手系、+X右・+Y上・+Z後ろ）。トラッカー・カメラ・真値にもOSC出力変換を適用しない。
  回転は正規化された `[x,y,z,w]`。未生成の初回応答は `world="none"`、`age_ms=null`、
  25個のLost関節、空のtrackers/cameras/views、nullのVR機器・floor_y・truth・provisional。
- `age_ms` はスナップショット生成からの経過時間。`floor_y` はこの世界の水平床高（未確定はnull、
  ボード床世界では0）。品質はGood→`High`、Degraded→`Low`、Lost→`Lost`。modeは融合の列挙名。
- `head` はnullまたは頭の回転・`source`（`Vr` / `Face` / `Body`）・品質・mode・観測年齢ms。
  頭の局所軸は+Xが本人の右、+Y上、+Z後頭部側。`hands`は常に`left`/`right`を持ち、
  各手はnullまたは`points`（手首、親指CMC/MCP/IP/先端、人差指〜小指MCP/PIP/DIP/先端の21項目）・品質・mode。
  点は`[x,y,z]`またはnull。左右は本人の解剖学的左右。頭・手は`joints`と同じ内部世界を使い、
  VR由来の融合結果も整列の逆変換が適用済み。出力用の整列変換を重ねない。
  `world="provisional"`では、仮3Dと同じ選択カメラ・仮定画角を使う顔PnPと手首固定の単眼手推定を表示する。
  品質は`Low`、modeは`Monocular`（手の保持中は`Predicted`）。頭は軽い平滑化、頭・手とも最大0.4秒保持する。
  仮表示は融合・OSC・VMC・校正に渡さない。`world="none"`と初回応答は`head:null,hands:{left:null,right:null}`。
- `cameras` は融合へ校正がインストールされているカメラと、仮表示に使用した追加カメラ。
  追加カメラは `state="Provisional"`, `weight=0`。未校正時は選択した1台の仮想的な姿勢だけを描く。
  `position` はカメラ中心、`rotation` は光学座標から世界への回転（外部校正Rの逆）。
  **光学軸は+Xが画像右、+Yが画像下、+Zがレンズ前方**。フラスタムはローカル+Zへ描く。
  `fov_deg=[水平,垂直]` は画像範囲と焦点距離・主点から求めるピンホール画角（歪み補正前）。
- `vr` は最新受信姿勢を同じ内部世界へ写したもの。VR世界なら恒等変換、ボード世界なら
  有効な整列の逆変換を使い、対応変換がなければ各機器null。機器の `age_ms` は受信からの経過時間。
- `views` は未校正・未インストール・重み0を含む各カメラの最新2D観測。受信から2秒超は除く。
  `size=[幅,高さ]`、`keypoints=[[u,v,score]|null,...]` は非ミラー・歪み込み画像のピクセル座標。
  各viewの`details`は常に51項目で、0〜20左手、21〜41右手、42〜50顔のDetailPoint順。
  形式は`keypoints`と同じ`[u,v,score]`またはnull。未対応の入力は全項目null。
  左上画素中心が(0,0)。2D表示にはVR・校正は不要。保持上限は最新32カメラ・各25身体点＋51詳細点。
- `truth` は通常null。デモだけ `{"joints":[[x,y,z]|null,...]}`（25点）を追加する。
  `world="provisional"` では真値と座標系が違うためnull。
- `provisional` は仮表示がなければnull、あれば
  `{"joints":6,"reason":"uncalibrated","camera":"Camera 0"}`。
  `joints` は仮関節数、`camera` は最も多く補ったカメラの表示名。
  `reason` は `uncalibrated`（未校正視点を使用）、`not_contributing`（校正あり・融合未参加）、
  `fill`（融合の欠測補完）。仮関節は `mode="Provisional"`, `quality="Degraded"`, `views=1`。
  `views` は参照した2Dが1視点という意味で、三角測量や精度の保証ではない。
  UIでは中空点・破線と「仮表示（2Dから推定・奥行きは目安）」、VRMでは「補間」として扱う。
- 仮表示はスナップショット生成時だけ計算する。受信から0.5秒以内、画像内の有限座標、
  `0 < score <= 1` の点を使う（2D表示と同じ閾値）。融合が位置を出した関節は常に優先し、
  融合・OSC・校正・配置支援・精度指標へ仮位置を渡さない。trackersは融合結果だけ。
  仮位置と視点選択・平滑化状態はメモリ内のみで、保存・ログ記録しない。
- 現在の世界と互換な校正がある視点では、骨格接続グラフで最寄りの融合関節のカメラ奥行き平面へ逆投影する。
  融合関節がなければ下記の体格尺度、さらに不足なら融合既定値2.5 mを使う。
  校正があって融合関節が全くない場合も、選択した1視点からの平面表示で、校正の世界座標を維持する。
- 未校正視点は1台のみ使用し、複数画像からの三角測量は行わない。初回は可視点数、同数なら平均scoreで選ぶ。
  選択を最低1秒保持し、その後は可視点2点以上または同数時の平均score 0.1超の改善で切り替える。
  選択視点の点が0.5秒より古いか利用不能なら即時に選び直す。
  内部校正があれば使用し、なければ水平画角60°・正方画素・画像中央の主点・歪みなしを仮定する。
  保存身長（なければ1.70 m）に対して肩幅0.23、肩中点〜腰中点0.288、腰幅0.16、耳間隔0.09の比率を仮定し、
  可視区間の正規化画像長から求めた奥行きの中央値を使う。奥行きは0.2〜20 mに制限し、時定数250 msの指数平滑化を行う。
  画像サイズ・内部校正の変更または0.5秒超の間隔で平滑化をリセットする。
- 校正も融合位置もない場合だけ `world="provisional"` とする。+Y上、床0、肩/腰の中心をX=Z=0、
  カメラは-Z側で正面を向く。全点を同じ奥行きへ置き、足/足首が見えればその最下点を床とする。
  足が見えなければ耳高0.936、鼻高0.94、肩高0.818、腰高0.53の身長比（この優先順）、
  それもなければ可視点中心を身長の0.5倍に置いて床を仮定する。欠測の足や他の関節は生成しない。
  融合位置がある世界へ未校正視点を補う場合は、共有する関節の差分の中央値による平行移動だけを表示用に行う。
  共有点がなければ床高のみ合わせる。これは外部校正ではなく、向きや奥行きの一致は保証しない。
  姿勢・遠近短縮・身体比率で大きくずれるため、仮表示を測定値として扱わない。

## `--demo` と `POST /api/admin/demo/calibrate`

起動時の `--demo` は保存しない。データは `<data_dir>/demo` 以下に分離し、通常設定・校正・
ペアリングを読み書きしない。起動ごとに未校正の1280×720仮想カメラ3台（30 Hz、1 px標準偏差の
合成ノイズ、時折低score）と合成head/左右wrist（約60 Hz）を通常の入力経路へ送る。
被写体は身長1.74 mの合成人体。24秒の連続ループで、最初の約3秒は腕を下ろして直立し、
その後は小さな平行移動・旋回・足踏み・腕振りを行う。脚は二関節の逆運動学、腕は肩・肘の回転で
生成し、身体校正が使う骨長を一定に保つ。VR校正start/status/finish/accept/cancelに加え、
`--demo --demo-no-vr` では合成VR入力を止め、身長1.74 mで身体校正を試せる。
約35秒収集すれば、ループ途中で開始しても学習区間（先頭70%）に直立区間を含む。
スマホ接続・実USB撮影・VR OSC受信・OSCQuery・OSC送信・資産自動取得は停止する。
デモ中の通常のOSC停止理由は `"demo"`。SteamVRモードではVR機器入力に合成姿勢を使い、
出力条件が揃えばドライバーに合成トラッカーを送信できる。登録・解除にはデモ用データ領域を使う。

`POST /api/admin/demo/calibrate` はデモ専用（通常起動は400）。本文不要。収集中のVR校正を
取り消し、既知の合成真値プロファイルをVR世界へインストールし、床を真値 `y=0` で上書きする。
プロファイルの品質値は合成fixtureの値で、推定結果・実機測定値ではない。保存せず即時に3D確認できる。
応答は他のengine操作と同じ `{ "ok": true }`。`--print-config` はdemoフラグと実効データ領域を表示する。

## `GET /api/admin/status` 応答の詳細

```json
{
  "app_version": "0.1.0",
  "output_enabled": true,
  "privacy": {
    "default_mode": "keypoints_only",
    "authenticated_peers": [{ "device_id": "123", "label": "phone-a", "path": "direct" }],
    "external_audit": "not_performed"
  },
  "link": {
    "transport": "mistlib",
    "signaling": "connecting",
    "room_joined": true,
    "pwa_url": "https://example.com/tc-mocap/",
    "pairing_open": false
  },
  "cameras": [{
    "key": "0:1", "device_id": "0", "index": 1, "label": "USB camera 1", "source": "usb",
    "state": "Active", "last_reason": "ValidationPassed", "weight": 1.0,
    "mode": "keypoints_only", "constraints": ["focus_unlocked"],
    "capture_fps": 59.8, "inference_fps": 58.1, "freshness_ms": 21.0, "inference_p95_ms": 9.5,
    "clock": { "quality": "Locked", "uncertainty_ms": 1.2 },
    "calibration": {
      "state": "collecting", "reproj_median_px": null, "reproj_p95_px": null,
      "session": {
        "stage": "intrinsics", "fit_views": 9, "validation_views": 3,
        "coverage": 0.62, "coverage_grid": { "cols": 8, "rows": 6, "cells": [true, false] },
        "tilt_spread_deg": 34.0, "hint": "MoveToUncoveredArea", "last_corners": 18,
        "world_views": 0, "ready": false, "error": null
      }
    },
    "monitor": { "status": "Ok", "ewma_px": 1.4 }
  }],
  "trackers": [{ "role": "Hip", "quality": "Good", "rotation_quality": "Good", "mode": "MultiView", "observation_age_ms": 12.0 }],
  "vr_input": { "head_age_ms": 8.0, "left_wrist_age_ms": null, "right_wrist_age_ms": 9.0 },
  "osc": { "target": "127.0.0.1:9000", "discovered": true, "sending": true, "rate_hz": 60, "oscquery_advertised": true, "disabled_reason": null },
  "steamvr": {
    "enabled": false, "installed": false, "registered": false, "steamvr_found": true,
    "steamvr_running": false, "restart_required": false, "driver_connected": false, "driver_version": null,
    "device_age_ms": { "head": null, "left_hand": null, "right_hand": null },
    "echo_error_mm": null, "sending": false, "rate_hz": 60, "disabled_reason": "disabled", "last_error": null
  },
  "fusion": { "step_p95_ms": 0.3, "contributing_cameras": 2 },
  "alignment": { "state": "none", "method": null, "progress": null },
  "vr_calibration": { "phase": "idle", "error": null, "progress": [], "result": null },
  "floor": { "state": "pending", "source": null, "height_m": null, "reason": "feet_not_visible", "samples": 0 },
  "vr_space": { "state": "pending", "reason": "need_vr", "residual_m": null },
  "placement": { "state": "insufficient", "hints": [{ "code": "SectorUncovered", "joints": ["LeftFoot", "RightFoot"], "sector": "back_right" }] },
  "setup": {
    "usb_inference": "ready", "auto_download_models": true, "download": null, "download_error": null,
    "board": { "board_id": "default", "squares_x": 7, "squares_y": 5, "square_m": 0.04, "marker_m": 0.03 }
  }
}
```

- `source`: `"usb"` | `"pwa"` | `"demo"`。`state`/`last_reason` は `mocap-camera-registry` の列挙名。
- `link.signaling`: `"starting"` | `"connecting"` | `"connected"` | `"failed"` | `"disabled"`（デモ）。`privacy.authenticated_peers[].path`: `"direct"` | `"unknown"`（mistlibから実経路を取得できない場合は `unknown`）。
- `calibration.state`: `"none"` | `"collecting"` | `"valid"` | `"invalid"` | `"stale"`。`session` は収集中のみ（それ以外は `null`）。
  `session.stage`: `"intrinsics"` | `"world"` | `"fitting"` | `"done"` | `"failed"`。`hint`: `MoveToUncoveredArea` | `TiltMore` | `MoveCloser` | `MoveFarther` | `HoldStill` | `PlaceOnFloor` | `Ready` | `NoBoard`。`coverage_grid.cells` は行優先。
- `monitor.status`: `mocap-calibration::monitor` の状態名。未接続・未校正は `null`。
- `vr_calibration`、`floor`、`vr_space`: 下記の印刷不要校正・床・VR空間監視のstatusと同じ。
  VR世界での出力には、採用済み校正に加えて `floor.state = "ready"` と
  `vr_space.state = "confirmed"` が必要。OSC停止理由は `osc.disabled_reason` で返す。
- `osc.disabled_reason`: SteamVRモードでは `"steamvr_mode"` を返す。`"emergency_stop"` を先に判定する。
- `steamvr`: 下記のSteamVR管理APIと同じ状態。
- `accuracy`: `{ "level": "low", "cameras": 1, "multiview_joints": 0, "monocular_joints": 16, "inferred_joints": 3,
  "regions": { "head": "measured", "torso": "measured", "left_arm": "inferred", "right_arm": "held", "left_leg": "lost", "right_leg": "measured" } }`。
  `cameras` は校正済み・同期済み・非staleで、300ms以内の観測があり寄与重みが正のカメラ数。
  関節数は現在のFusionStatsから取得し、保持・補間を計測数へ加算しない。
  `level`: 0台は`none`、1台または多眼関節数が単眼・補間・保持の合計以下なら`low`。
  残りは2台かつ体幹4関節が多眼なら`medium`、3台以上かつ多眼が過半数なら`high`。
  実測精度の保証ではなく、現在の観測構成の区分。
  `regions` は`measured|inferred|held|lost`。体幹は両肩・両腰、腕は肩・肘・手首、脚は腰・膝・足首。
  各部位の最も弱い状態を返す（lost→held→inferred→measured）。頭だけは取得できた鼻・耳の状態を使い、全欠測ならlost。
  仮3Dプレビューはこの集計に含めない。
- `alignment.state`: `"none"` | `"collecting"` | `"valid"` | `"invalid"`。`method`: `"contact"` | `"auto"` | `null`。
  `valid` のとき `residual_rms_mm`、`validation_error_mm` を追加。自動整列の収集中は `progress` に
  `{ "samples": 420, "coverage": 0.7, "hint": "MoveArmsWider", "ready": false }`。
  収集上限・入力不良・120秒の期限切れでは `invalid` に移行し、`error` に日本語の説明を返す（通常は `null`）。
  再収集またはキャンセルが可能。自動整列の観測不足時の `hint` は `CollectMore`。
  接触整列の収集中（および収集後の `invalid`）は `progress` に
  `{ "points": [{ "id": "p1", "board_xyz_m": [0, 0, 0], "validation": false, "samples_left": 2, "samples_right": 0 }], "ready": false }`
  を返す（`board_xyz_m` は利用者が入力したボード座標で、関節座標ではない）。`ready` は推定に必要な対応点・検証点の標本がそろったこと。
  UIは再読み込み後もこの値から点一覧と標本数を復元する。
- `placement`: カメラ配置支援。関節座標は含めない。`state`: `"ok"` | `"insufficient"` | `"unavailable"`
  （校正済みで寄与中のカメラが無い・人物未検出・観測が古い場合は `unavailable` で `hints: []`）。
  `hints[].code`: `"NoView"`（直近の有効観測なし）| `"SingleView"`（1視点のみ）| `"NarrowBaseline"`（視線の交差角が不足）|
  `"SectorUncovered"`（体の向き基準でその方位にカメラが無く、対象関節の観測が不足）。
  `joints`: `Hip` | `Chest` | `LeftKnee` | `RightKnee` | `LeftFoot` | `RightFoot` の配列。
  `sector`: 利用者の正面を基準にした方位 `"front"` | `"front_right"` | `"right"` | `"back_right"` | `"back"` | `"back_left"` | `"left"` | `"front_left"`、該当しなければ `null`。
  配置支援はカメラの追加・向き調整を提案するだけで、VR装着中の利用者へ移動を指示しない。値は短時間で揺れないよう平滑化・ヒステリシスを持つ。
- `cameras[].constraints`: `"focus_unlocked"` | `"exposure_unlocked"` | `"white_balance_unlocked"`。`[]` は全固定、`null` は情報なし。
- `setup.usb_inference`: `"ready"` | `"runtime_missing"` | `"model_missing"` | `"downloading"` | `"download_failed"`（PC直結カメラの推論準備状態）。
- `setup.auto_download_models`: 自動取得の有効・無効。既定は `true`。設定または起動引数 `--no-download` で無効にできる。
- `setup.hand_model`: `"ready"` | `"missing"` | `"downloading"` | `"download_failed"`。任意の手精細化モデルの資産準備状態。
  欠落・取得中・失敗でも身体モデルが準備済みなら`usb_inference="ready"`を維持する。`ready`は配置確認でありGPU実行保証ではない。
  内蔵manifestは自動取得設定にかかわらず起動時にローカル更新する（内容が異なる場合だけ、所有者限定・原子的置換）。
  実行中のUSB推定器はmanifest・手資産の更新を検出して再読込し、失敗時は既存の身体推定器を維持する。
- `setup.download`: `downloading` のとき `{ "artifact": "<成果物名>", "received_bytes": 0, "total_bytes": 1234 }`、それ以外は `null`。
  バイト数は非負整数（u64）。`received_bytes: 0` は取得前であり欠測ではない。総量が0または未取得ならUIは割合を表示しない。
  成果物ごとの進捗であり、全ファイルの合計ではない。成果物が切り替わると受信量も切り替わる。
- `setup.download_error`: `download_failed` のとき下記の理由コード、それ以外は `null`。URL・保存先・例外の詳細は含めない。

## USB推論環境の自動取得

固定版ランタイム・モデルを起動時にバックグラウンドで検証し、不足・破損分を取得する（ADR 0009）。取得先は
`nuget.org` / `download.openmmlab.com`。管理UIは取得先と学習データ条件の未検証を表示する。追加の同意操作は不要。
`--no-download` でも既存のオフライン配置は使用できる。

| メソッド・パス | 本文 | 効果 |
|---|---|---|
| `POST /api/admin/setup/download` | なし | 推論環境の検証・取得を開始・再試行。正しい既存ファイルは再取得しない。202で `{ "started": bool }`。進行中の要求は冪等で別の取得処理を作らない。明示要求のため自動取得が無効でも開始できる（設定値は変更しない） |

`started` はこの要求で新たに取得処理を開始したかを表す。完了は `GET /api/admin/status` で確認する。
準備中・取得失敗中はUSB開始が400（`invalid_input`）になる。取得成功後は再起動せず開始できる。
UIは取得中・準備完了・自動取得無効のとき再試行を無効にする。失敗理由は以下のとおり。

| 理由コード | 意味 |
|---|---|
| `https_required` | HTTPS以外の取得先 |
| `redirect_refused` | 許可されない転送先 |
| `http_error` | HTTP・接続エラー |
| `size_overflow` | 固定サイズの上限超過 |
| `truncated` | 取得途中の終了・サイズ不足 |
| `hash_mismatch` | SHA-256不一致 |
| `io_failed` | ファイル読み書きの失敗 |
| `zip_invalid` | 安全性・整合性の検査に通らないアーカイブ |
| `cancelled` | 取得中断 |
| `unsupported_platform` | 自動取得非対応の環境 |
| `worker_failed` | バックグラウンド取得処理の失敗 |
| `custom_paths` | 独自のモデル・ランタイム保存先を指定しているため自動配置できない |

## 端末ペアリング（mistlibリンク）

| メソッド・パス | 本文 | 効果 |
|---|---|---|
| `GET /api/admin/state` | なし | `{ "pairing_open": bool, "expires_at_ms": n\|null, "pending": [{ "pending_id": "...", "label": "...", "sas": "123456", "device_id": "..." }], "devices": [{ "device_id": "...", "label": "...", "key_fingerprint": "hex", "connected": bool }] }` |
| `POST /api/admin/pairing/open` | なし | 120秒・単回使用の招待を作る。応答 `{ "invite_id": "...", "expires_at_ms": n }`。招待URLそのもの（秘密を含む）はQR画像でのみ返す |
| `GET /api/admin/pairing/qr.svg` | なし | 受付中の招待URL（`<pwa_url>#v=2&...`）のQR SVG。受付外は404 |
| `POST /api/admin/pairing/close` | なし | 招待を破棄 |
| `POST /api/admin/pairing/{pending_id}/approve` / `reject` | なし | 端末とPCに同じ6桁SASが表示されていることを利用者が確認して承認 |
| `DELETE /api/admin/devices/{device_id}` | なし | 失効。接続中ならリンクを閉じる |

## カメラ・出力

| メソッド・パス | 本文 | 効果 |
|---|---|---|
| `POST /api/admin/output` | `{ "enabled": false }` | 緊急停止。姿勢出力とPC直結カメラの取得を止める。スマホの撮影は端末で停止する |
| `POST /api/admin/cameras/{key}/suspend` / `resume` | なし | 統合から一時除外/復帰（品質ゲートは無効化しない） |
| `GET /api/admin/usb/devices` | なし | `[{ "index": 0, "label": "...", "modes": [{ "width": 1280, "height": 720, "fps": 60, "format": "NV12" }] }]` |
| `POST /api/admin/usb/{index}/start` | `{ "width": 1280, "height": 720, "fps": 60 }` | 取得開始。応答は実際に確定したモード |
| `POST /api/admin/usb/{index}/stop` | なし | 取得停止・デバイス解放 |

## SteamVRモード（実験的）

成功応答はすべて `status.steamvr` と同じオブジェクト。ドライバーと出力条件は [SteamVR仕様](steamvr.md) を参照。

| メソッド・パス | 本文 | 効果 |
|---|---|---|
| `GET /api/admin/steamvr` | なし | SteamVRモードとドライバーの状態を取得 |
| `PUT /api/admin/steamvr` | `{ "enabled": true }` | `config.json` の `vr_source` を `"steamvr"` に保存して即時切替。`false` は `"vrchat_osc"` |
| `POST /api/admin/steamvr/install` | なし | `<data_dir>/steamvr/tc_mocap/` に一時ディレクトリ経由でパッケージを配置し、`vrpathreg.exe adddriver` で登録 |
| `POST /api/admin/steamvr/uninstall` | なし | `vrpathreg.exe removedriver` で登録解除し、パッケージを削除 |

- `enabled`: 現在の `vr_source` が `"steamvr"`。切替時はVR入力のキャッシュとVR整列をクリアする。別ソースで採用した `world = "vr"` のプロファイルはディスク上に保持し、現在の融合から外して再校正を案内する。
- `installed`: パッケージの必要ファイルがあり、配置済みDLLとアプリ横のDLLのハッシュが一致する。`registered`: `%LOCALAPPDATA%\openvr\openvrpaths.vrpath` の `external_drivers` に該当するパッケージのパスがある。
- `steamvr_found`: パス設定ファイルが指すランタイムに `bin\win64\vrpathreg.exe` がある。`steamvr_running`: `vrserver.exe` が実行中。起動後の登録・配置や、配置後に起動中のSteamVRへまだ接続できていない状態を `restart_required` で通知する。
- `driver_connected`: 直近1秒以内に有効な `DeviceFrame` を受信し、`ack_session` がアプリの現セッションまたは `0`。`driver_version` はバージョン番号または `null`。`device_age_ms` は機器別の姿勢受信からの経過、`echo_error_mm` はほぼ同時刻の送信位置とエコー位置の最大距離。未取得の値は `null`。
- `sending`: トラッカーの送信状態。`rate_hz`: 送信率設定（既定60 Hz）。`disabled_reason`: 送信中は `null`、停止時の優先順は [停止理由一覧](steamvr.md#停止理由) を参照。
- `last_error`: `"dll_missing"` | `"steamvr_running"` | `"vrpathreg_failed"` | `"io_error"` | `"bind_failed"` | `null`。インストールでアプリと同じディレクトリに `driver_tc_mocap.dll` が無ければHTTP 404 `{"error":"dll_missing"}`。SteamVR実行中にDLLを変更するインストール、または実行中のアンインストールはHTTP 409 `{"error":"steamvr_running"}`。

## VR校正（印刷不要・既定）

1〜4台をVR世界へ校正する（[ADR 0010](decisions/0010-vr-anchored-calibration.md)）。
採用済みVRカメラと未採用カメラがある場合、startは未採用カメラだけを対象とし、
既存space_id・共有オフセットを固定して追加する。既存カメラのprofile・床・OSCを保持する。
既存の空間監視がrecalibration_requiredの場合、または対象がすべて採用済みの場合は全体を再校正する。
追加中も既存カメラの空間監視・鮮度条件は継続し、不一致や欠測時は通常通り出力を止める。
accept時に既存profile/参加カメラが変わっていた場合は採用を拒否する。
入力はhost時刻へ変換済みの生の2D耳・手首観測と、選択中のVR入力の姿勢。
`vrchat_osc` はVRChatの頭・手首、`steamvr` はHMD・左右コントローラーを使う。
頭の共有オフセット上限は0.20 m。手首は `vrchat_osc` で0.15 m、`steamvr` で0.25 m。
校正済み/予測3DやVRから逆投影した2Dは使わない。solveは撮影・OSCスレッド外で実行する。
以下の変更要求にも冒頭のHost/Origin/管理ヘッダー/サイズ制限を適用する。

| メソッド・パス | 本文 | 効果 |
|---|---|---|
| `POST /api/admin/vr-calibration/start` | なし | 稼働中のカメラを対象に新しい収集を開始 |
| `GET /api/admin/vr-calibration/status` | なし | 下記 `vr_calibration` を返す |
| `POST /api/admin/vr-calibration/finish` | なし | 収集を終了し非同期solveを開始。202で `{ "ok": true }`。完了・合否はstatusを再取得 |
| `POST /api/admin/vr-calibration/cancel` | なし | 収集・未採用結果を破棄 |
| `POST /api/admin/vr-calibration/accept` | なし | 合格したreview結果だけを採用しカメラ別プロファイルを保存 |
| `GET /api/admin/floor/status` | なし | 下記 `floor` を返す |
| `POST /api/admin/floor/manual` | `{ "height_m": 0.0 }` | 有限で原点から±100m以内のVR世界の床高を指定。空間監視は省略しない |
| `POST /api/admin/floor/board` | `{ "key": "0:1" }` | 同じカメラの採用済み床ボード校正とVR校正からVR床高を算出。構成・camera epoch一致・上方向の差5°以内が必要。切断や幾何変更後の床基準は再使用しない |
| `GET /api/admin/vr-space/status` | なし | 下記 `vr_space` を返す |

`vr_calibration.phase`: `"idle"` | `"collecting"` | `"solving"` | `"review"` |
`"accepted"` | `"failed"`。snapshotのロック取得中は一時的に `{ "phase": "busy" }` だけを返す場合がある。
UIはその場合に状態を確定せず再取得する。`finish`が受理された時点では未採用。
`report.passed` のときだけ `review`、不合格は `failed` に移る。
`Ready` hintはsolveを試せるという意味で合格ではない。`error` は収集/計算エラーコードまたは `null`。
品質不合格の理由は `result.failed_gates` を読む。
収集上限・入力不良を明示エラーとし、暗黙の無限収集やゲート緩和はしない。

`progress` はカメラ別配列で、`key`、`label`、`hint`、`samples`（頭・左手首・右手首の順）、
`duration_s`、`camera`、`occupied_cells`（4×4格子）、`hull_fraction`、`principal_std_m`、
`depth_ratio`、`rotation_diversity`（頭・左・右の順）を返す。
収集中の `depth_ratio` は `null` であり、移動量を深度の広がりと呼ばない。
`hint`: `NeedVr` | `KeepEarsVisible` | `MoveHandsToImageEdges` | `StepCloser` | `StepFarther` |
`RotateWrists` | `RaiseAndLowerHands` | `TurnHead` | `CollectMore` | `Ready`。
座標・機器姿勢・生の観測は含めない。

`result` は未計算なら `null`。計算後は `passed`、`confidence`、`validation`（`single_camera|cross_camera`）、
`failed_gates: [{ "key": null, "gate": "<reason>" }]`（keyは対象カメラ文字列、全体ゲートならnull）、
`cameras: [{ "key": "0:1", "holdout_median_px": 3.0, "holdout_p95_px": 8.0, "lag_ms": 20.0, "focal_std_px": 2.0 }]`、
`conditioning_ratio`、`cross_camera` の品質概要を返す。再投影統計は720p換算。
`confidence`: `SingleCameraUnverified`（単眼・低信頼）| `TwoCameraConsistencyOnly`（2台・低信頼、
カメラ除外検証なし）| `IndependentMultiCamera`（他の2台以上を使ったカメラ除外検証あり）。
3台以上の区分も独立した実空間真値による精度保証を表さない。`cross_camera` は `null` または
`{ "samples": n, "device_samples": [n,n,n], "failed_intersections": n, "rms_m": n, "p95_m": n }`。
数値は実機の誤差保証・信頼区間ではない。
solverのoffset/外部姿勢はローカル保存用プロファイルにだけ保持し、statusへ出さない。

`floor`: `{ "state": "pending|ready", "source": null, "height_m": null, "reason": "<reason>", "samples": 0, "low_confidence": false }`。
`source` は `null` | `"estimated"` | `"manual"` | `"board"`。`height_m` はVR世界での水平床高。
solverは床を推定せず、採用後に2台以上から三角測量した両足の踵/つま先を用い、
2秒・20標本以上の安定窓で左右各足の低い側10パーセンタイルを平均して推定する。
単眼時は床推定専用の一時fusionを新鮮なVR頭位置・共有オフセットで初期化し、
その後の実観測の踵・つま先から単眼融合した足位置を同じ安定窓へ入れる。
初期化フレームから足を除き、既定床平面からの深度を推定根拠に使わない。
この専用passは一時床をカメラより上に置き、下向きの足rayが仮床と交差しないようにして、
関節ごとの床深度priorも無効化する。推定した床高をそのpassへ戻さない。
補間・保持した足、150msより古い足、足長45cm超、VR頭から平均足高までが0.8〜2.5m外は採用しない。
高さの10〜90パーセンタイル差4cm以下、位置の90パーセンタイル半径8cm以下、左右床高差5cm以下が必要。
単眼床は`low_confidence:true`。2台以上の安定した足が得られれば多眼床で更新できる。
確定前の観測不足・不安定はpending。確定後は歩行・足遮蔽中も床高を保持し、カメラ削除や再校正で推定をリセットする。
`reason`: `null` | `need_camera` | `feet_not_visible` | `collecting` | `feet_moving` |
`uneven_feet` | `stale` | `invalid_geometry`。
上書きの優先順位はmanual→board→estimated。手動/ボード上書きは高さだけで`low_confidence:false`。
ボード上書きには同一プロセス内で受理済みの同じカメラの床ボードプロファイルが必要。
VRプロファイル保存後に再起動するとボード参照は復元されないため、必要なら同じ構成で再取得する。

`vr_space`: `{ "state": "pending|confirmed|recalibration_required", "reason": "<reason>", "residual_m": null, "median_px": null, "p95_px": null }`。
`reason`: `null` | `need_camera` | `landmarks_not_visible` | `need_vr` | `stale` |
`invalid_geometry` | `confirming` | `disagreement`。
保存VRプロファイルを読んだ直後はpending。2台以上のraw耳中点/手首の三角測量とlag/offset適用済み
VR点が8cm未満で1秒継続して初めてconfirmedとする。15cm超の不一致が1秒継続すると
recalibration_requiredをラッチしOSCを止める。必要な観測が300msより古ければ出力を続けない。
単眼時は、lag補正済みの同時刻のVR頭・両手首に共有オフセットを適用し、
raw耳中点・両手首への再投影残差（720p換算）を直近0.6秒に保持する。
最低6フレーム・0.5秒の窓で中央値6px以下かつp95 18px以下が1秒続けばconfirmed。
中央値12px以上またはp95 36px以上が1秒続けばrecalibration_requiredをラッチする。
中間帯は確定状態を保持するがタイマーを蓄積しない。必要な点・VR・新鮮なカメラを失うとpendingへ戻る。
単眼では`median_px`/`p95_px`を返し`residual_m:null`、多眼では逆とする。
奥行き方向の移動など投影をほぼ変えないVR空間変化は単眼だけで識別できない。
単眼校正も時間holdout・全数値/退化ゲートが必要で、cross_cameraはnull、validationはsingle_camera。
単眼の床・空間確認が成立すればOSC送信可能。未観測部位のLostは送信せず、融合が報告した計測・補間・保持を使う。
すべて未調整の設計閾値で、実機未検証。詳細は[conventions.md](conventions.md)。

採用プロファイルの `method = "vr_anchored"`、`world = "vr"` と、同じVR空間の `space_id`・共有オフセットにより
世界の混在を拒否する。旧ファイルはserde既定で `board` / `board_floor`。
`CalibrationProfile` と `VrAnchoredMetadata` の `vr_source` は `"vrchat_osc"` または `"steamvr"`。
旧プロファイルで省略された場合は `"vrchat_osc"`。ボード・身体世界からの剛体VR整列も入力ソースに紐づく。
ボード世界だけの構成では下記の既存VR整列を維持し、VR世界ではidentity整列を用いる。

## ボード校正（任意・アプリ内）

ボードは `PUT /api/admin/calibration/board` で定義する（OpenCV CharucoBoard、`DICT_4X4_50`、既定パターン）。
印刷用SVGは `GET /api/admin/calibration/board.svg`（現在の定義、実寸mm）。

| メソッド・パス | 本文 | 効果 |
|---|---|---|
| `PUT /api/admin/calibration/board` | `{ "squares_x": 7, "squares_y": 5, "square_m": 0.04, "marker_m": 0.03, "board_id": "default" }` | ボード定義（実測値を入れる） |
| `GET /api/admin/calibration/board.svg` | なし | 現在のボードの印刷用SVG（100%印刷、実寸を測って定義を更新するよう案内） |
| `POST /api/admin/calibration/{key}/session/start` | `{}` | 校正セッション開始。USBはPCで検出、スマホへは `CalibrationControl{enabled:true}` を送り端末内で検出させる。開始中はそのカメラを統合から外す |
| `POST /api/admin/calibration/{key}/session/world` | なし | 内部校正を確定し、床に置いたボード（表を上、ワールド原点）の静止観測段階へ進む |
| `POST /api/admin/calibration/{key}/session/intrinsic/finish` | なし | 内部校正だけを品質検証・保存。床段階へ進まず、構成一致する後続VR校正の既知内部パラメーターに使う |
| `POST /api/admin/calibration/{key}/session/finish` | なし | 外部校正・品質ゲート→合格ならプロファイル保存・有効化。応答に品質値 |
| `POST /api/admin/calibration/{key}/session/cancel` | なし | 破棄（スマホへ `enabled:false`） |
| `POST /api/admin/calibration/{key}/import` | `CalibrationProfile` JSON | 外部作成プロファイル（開発者ツール）。品質ゲート通過時のみ有効化 |
| `DELETE /api/admin/calibration/{key}` | なし | プロファイル削除 |

`session/finish` の成功応答は `{ "ok": true, "quality": { "reproj_median_px": n, "reproj_p95_px": n } }`。
既にそのカメラのVRプロファイルが採用済みなら、ボード結果は同一プロセス内の床参照として保持し、
融合中・保存済みのVRプロファイルを置き換えない。床参照は `floor/board` で明示的に使う。
`quality` は独立検証観測の再投影統計であり、値が無ければ `null`。品質不合格は共通エラー応答を返す。

カメラ構成（lens/crop/focus）はワイヤ契約に無いため、デスクトップが記述子から導出し、導出したこと
を `CalibrationProfile.configuration` に記録する（USB: `lens_id = "usb-<index>"`、crop = 取得解像度全体、
focus = 記述子の固定状態。スマホ: `lens_id = "<facing>-<camera_index>"`、crop = 報告解像度全体、
focus = `focus_locked ? Locked : Auto`）。`config.json` の `camera_configurations` があればそれを優先する。

## ボード世界のVR整列（任意）

以下は従来のボード世界プロファイル用。VR校正済みカメラには追加の整列は不要。

ボード座標 `board_xyz_m` は床置きボードの座標（原点=外側の角、x=列方向、y=行方向、z=0）。
デスクトップがワールド座標（+Y上、床 y=0）へ変換する。

| メソッド・パス | 本文 | 効果 |
|---|---|---|
| `POST /api/admin/alignment/start` | `{ "tip_offset_m": [0, 0, 0.1], "points": [{ "id": "p1", "board_xyz_m": [0,0,0] }, ...], "validation_point_ids": ["p4"] }` | 接触整列（基準経路）の収集開始 |
| `POST /api/admin/alignment/sample` | `{ "point_id": "p1", "hand": "right" }` | 現在の手首姿勢から先端位置の標本を記録 |
| `POST /api/admin/alignment/finish` | なし | 剛体変換を推定し検証点で確認 |
| `POST /api/admin/alignment/auto/start` | なし | 自動整列（実験的、ADR 0007）の収集開始。頭・手首を大きく動かす |
| `POST /api/admin/alignment/auto/finish` | なし | 推定・検証ゲート。合格時のみ出力を有効化 |
| `POST /api/admin/alignment/cancel` | なし | 収集中の整列を破棄（有効な整列は維持） |

## 診断

| メソッド・パス | 本文 | 効果 |
|---|---|---|
| `GET /api/admin/metrics` | なし | `mocap-diagnostics` の `MetricsSnapshot`（数値のみ） |

## 身体基準の校正（VRなし・実験的）

既存の管理APIと同じ127.0.0.1、Host/Origin、管理ヘッダー、本文サイズ、rate、no-storeガードを適用する。
1〜4台の開始済み・時計同期済みカメラを使用する。1台は低信頼の単眼校正。観測はメモリだけに保持し、画像・関節列を保存しない。

| Method | Path | 内容 |
|---|---|---|
| POST | `/api/admin/body-calibration/start` | `{"height_m":1.70}`（任意で`"mode":"full"`）。有限値0.9〜2.3 mのみ。最後の身長をconfigへ保存。追加は`{"mode":"add_camera","cameras":["0:1"]}` |
| GET | `/api/admin/body-calibration/status` | 以下のセッション状態 |
| POST | `/api/admin/body-calibration/finish` | 202。専用ワーカーでsolveし、撮影/fusionを待たせない |
| POST | `/api/admin/body-calibration/accept` | 合格結果だけを全対象カメラへ採用 |
| POST | `/api/admin/body-calibration/cancel` | 収集/計算結果を無効化。採用済みprofileは保持 |

statusは `/api/admin/status.body_calibration` にも含む。
`phase` は idle / collecting / solving / done / failed / cancelled / accepted。
`done` は合格結果のレビュー待ちで、採用とは区別する。
`elapsed_s`、`height_m`、`phase_hint`（最初の3秒「3秒まっすぐ立つ」、以降は台数とmodeに応じた動作案内）を返す。
単眼の初期校正は直立したまま左右へ移動し、単眼参照からの追加は前後に動かずゆっくり横へ移動する。
`progress[]` はkey/labelとライブラリのframes、usable_frames、duration_s、coverage_percent、
motion_fraction、pair_overlap、hintを含む。Readyはsolveを試せる助言であり合格ではない。
`mode` は`full`または`add_camera`。`result` はpassed/confidence/failed_gates、monocular/assumed_fov/bone_length_relative_mad、座標なしのworld/world_evidence/optimization/cross_camera、
カメラ別の検証再投影中央値/p95・lag_ms・focal_relative_stdのみ。カメラ姿勢や観測列は返さない。
全13ゲートはライブラリの列挙名で返す。失敗はfailedのまま理由を確認できる。

各カメラ3,000frameまたは120秒で自動solveする。キュー超過・カメラepoch/session/設定/時刻不確かさ/検出モデル変更は失敗にする。
acceptは世代・接続・設定を再確認し、method `body_anchored` / world `body_floor` のprofileをまとめて導入する。
保存するbody_anchoredメタデータは入力身長、共有space_id、lag、数値品質要約のみ。別solve/worldの混在は拒否する。
`body_anchored.monocular`・`assumed_fov`・`incremental`は追加フラグで、旧profileではfalse。
単眼は`SingleCameraUnverified`。未知焦点が動作から識別できない場合は水平60°の仮定を明示する。
単眼のholdout残差は時間予測の整合性であり、奥行きの独立検証ではない。

`add_camera`は対象キーを1つだけ要求し、身長の同時指定は400で拒否する。1〜3台の既存の
`body_floor`カメラと未導入の対象カメラが必要。既存worldのspace_id・身長・床を保持し、採用で
変更するのは追加カメラのprofileだけ。既存カメラのepoch/session/設定/profile変更・切断で失敗する。
専用workerの参照fusionへ既存カメラだけを入力し、対象と時刻を合わせたMultiView関節を使用する。
既存が1台の場合だけMonocular関節を重み0.25で許可し、追加結果も低信頼にする。
Inferred/Predicted/Lost関節を校正の参照にはしない。時刻holdoutは対象カメラの観測をfitから除外するが、
既存worldの系統誤差を検証しない。単眼起点の誤差は追加後も継承するため、全カメラを使う`full`で
校正をやり直してworld全体の精度を改善できる。未知レンズの追加ではsquare pixels・画像中央主点・歪み0を仮定し、
焦点距離と姿勢を推定する。残留lagは推定しない（0秒）。同期が不十分なら品質ゲートで拒否する。
床y=0で融合・preview・VRMを利用できる。preview.worldもbody_floor。
VR未受信時はosc.disabled_reason=`vr_not_available`、VR受信後も剛体整列までは`alignment_required`。
body_floorから既存の接触/自動VR整列を利用できる。自動整列は実験的。
デモは常にOSC送受信を停止する。
`--demo --demo-no-vr`で合成VR入力も停止する。実機の精度・床・身長仮定は未検証。
`MOCAP_DEMO_CAMERAS=1`（1/2/3、既定3）でデモの仮想カメラを制限できる。CLI引数は追加していない。

## VMC出力

`GET /api/admin/vmc` と `PUT /api/admin/vmc` は
`{"enabled":false,"target":"127.0.0.1:39539","idle_unseen":false}` を読み書きする。
PUTは全3フィールドが必須。同一Originと管理ヘッダーが必要で、保存成功後に適用する。
宛先は数値IP・非ゼロportのみ。loopback、または明示操作で承認したprivate LAN/ULAの
完全一致endpointを許可する。public、link-local、CGNAT、multicast、unspecifiedは禁止。
LAN承認はプロセス内だけで、起動ごとに管理UIの保存操作が必要。CLI/configだけでは承認しない。
`Purpose::VmcOutput` はQuest OSCの承認と独立する。UDPは暗号化・受信者認証を持たない。

`status.vmc` は `enabled`、`target`、`idle_unseen`、`sending`、`rate_hz`（実送信頻度、初回集計まで0）、
`bones_sent`（最後に送信した骨数）、`disabled_reason` を返す。理由は
`disabled` / `no_calibration` / `no_pose` / `target_denied` / `emergency_stop` / `send_failed`、送信可能時はnull。
校正済みworldの融合関節（単眼・補間を含む）を最大60 Hzで送る。非ブロッキングUDP、
1 datagram最大1,200 bytes、OSキュー混雑時はそのframeを捨て、再送・代替経路・座標ログは無い。
body_floorは自身の床座標、VR worldはOSCと同じ確認済みVR座標、整列済みボードworldはVR座標を用いる。
未整列のボードworldもその床座標で送れる。freshな頭のVR回転だけを正規化頭軸として利用し、
取り付け回転未校正のコントローラー回転は骨へ直接流用しない。手首位置は融合を通す。
頭の回転は新鮮なVR上書き→融合の頭（顔または身体）→耳・鼻の推定の順に選び、
胸から頭への回転の40%を首、残りを頭に配分する。手のひらの4点から手首回転、
詳細点がそろう指だけ左右各15ボーンを追加する。指のT-pose・角度制限はcrateのREADMEを参照。
`--demo`でもloopback VMCは使用可能。VRChat OSCは引き続き停止する。

未観測部位は既定では省略し、受信側の前の姿勢が残る。
`idle_unseen:true` は部位全体のLostが2秒を超えると、約0.5秒（95%）で腕を下げた直立の局所回転へ戻す。
骨名・正規化T-pose互換性は [vmc-out](../crates/vmc-out/README.md) を参照。実受信アプリは未検証。
`POST /api/admin/output {"enabled":false}` はVMCも即停止する。
同APIの任意追加フィールド `osc_enabled` はOSCだけのON/OFFで、VMCには影響しない。
`status.osc.enabled` はその状態。再起動時はOSC有効。VMCの有効状態はconfigへ保存する。
