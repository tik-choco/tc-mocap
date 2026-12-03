# VRChat OSC ブリッジ

対象は `mocap-vrchat-bridge`。公開文書に基づく。文書上の仕様と合成入力のテスト結果を区別する。実クライアントとの互換性は未検証。

## アドレスと型

| 方向 | アドレス | OSC 型と意味 |
|---|---|---|
| 本アプリ → VRChat | `/tracking/trackers/{1-8}/position` | `,fff`: XYZ、メートル |
| 本アプリ → VRChat | `/tracking/trackers/{1-8}/rotation` | `,fff`: XYZ Euler、度 |
| VRChat → 本アプリ | `/tracking/vrsystem/head/pose` | `,ffffff`: 位置 XYZ + 回転 XYZ |
| VRChat → 本アプリ | `/tracking/vrsystem/leftwrist/pose` | 同上 |
| VRChat → 本アプリ | `/tracking/vrsystem/rightwrist/pose` | 同上 |

`/tracking/trackers/head/position` と `/rotation` は VRChat への整列入力であり、頭の出力ではない。本ブリッジはこれらを送らない。カメラ世界座標と VR 座標を合わせた後に head 自動整列を重ねて二重補正しない。

既定のアプリ内 ID は腰=1、左足=2、右足=3、胸=4、左膝=5、右膝=6、左肘=7、右肘=8。これは VRChat の公式な部位指定を意味しない。`OutputConfig.tracker_ids` は上書き可能で、未指定分を含む全マップが 1〜8 の重複しない並べ替えであることを検査する。MVP の呼び出し側は腰・両足の3点だけを渡す。

## 座標変換

内部は右手系、+X 右、+Y 上、+Z 後方、メートル、単位 quaternion。Unity は左手系、+X 右、+Y 上、+Z 前方、メートル。

```text
S = diag(1, 1, -1)
p_unity = S p_internal = (x, y, -z)
R_unity = S R_internal S
p_internal = S p_unity
R_internal = S R_unity S
```

`coords::reflect_rotation` は quaternion を回転行列へ変換してこの基底変換を適用する。quaternion の一成分だけを個別に反転する方法は使わない。

Unity の Euler は度数の X,Y,Z の順で送る。適用順は Z→X→Y であり、列ベクトルに対して `R = Ry(y) Rx(x) Rz(z)`、quaternion は `q = qY qX qZ`。

回転行列を `m` とすると、通常の抽出は次の通り（添字は0始まり）。

```text
c = hypot(m10, m11)
x = atan2(-m12, c)
y = atan2(m02, m22)
z = atan2(m10, m11)
```

`c <= 1e-10` のジンバルロックでは `z = 0`、`y = atan2(-m20, m00)` を選ぶ。Euler の一意性や角度の連続性は保証しないが、復元した回転は同じになる。内部の右向き yaw 90° は Y 軸まわり −90°で、Unity Y=+90°へ変換される。下向き pitch 30° は内部 X=−30°、Unity X=+30°。内部 Z=+45° の roll は Unity Z=+45°。

## OSC 出力と欠測

[SteamVRモード](steamvr.md) が有効な間は、VRChatへのOSCトラッカー送信を停止する（`osc.disabled_reason = "steamvr_mode"`）。

`OscTrackerSink` は `mocap_core::TrackerSink` を実装する。同一 `HostTime` の全トラッカーについて位置と回転を1個の UDP OSC bundle に収める。入力時刻不一致、重複 role、非有限値、非単位 quaternion、float32 変換後の非有限値を拒否する。bundle timetag は OSC の immediate `(0, 1)`。プロセス内の単調時刻を NTP 時刻として送らない。

既定の最大出力率は60 Hzで、90 Hz等も設定可能。上限は1000 Hz。実際の送信間隔を単調時計で制限し、過剰な呼び出しはその batch を破棄する。待機や蓄積を行わず、UDP socket は非ブロッキング。送信失敗や宛先欠落は `BridgeError` として呼び出し側へ返す。

位置品質または回転品質が Lost の場合、既定 `LostPolicy::SkipLost` はそのトラッカーの送信を停止する。残りは送信する。`StopBatch` は Lost を含む出力全体を停止する。最後の正常姿勢を無期限に送る保持モードは実装しない。欠けたトラッカーに対する VRChat の挙動は未検証。

## OSC 入力と時刻

`OscPoseReceiver` は `mocap_core::VrPoseSource` を実装する。呼び出し側が clone を受信タスクへ渡し、`receive_once().await` を継続的に実行する。`latest(device)` は保存済みの最新値を読むだけで、I/O を行わない。受信タスクのエラーを UI 等へ伝え、パケット不正などの回復可能なエラー後は継続可能。

受信値は6個の OSC Float に限定し、NaN/Infinity や別の型を拒否する。未知のアドレスは無視する。datagram は最大8192 byte、bundle の深さは8、packet 数は128、型タグ長は128、配列深さは8まで。認識した不正 pose が1個でもあれば、その datagram の pose を全て反映しない。

`received_at = HostClock::now()` は UDP 受信完了直後に取得する。同じ datagram の全 pose は同じ受信時刻を持つ。送信側 bundle timestamp はホスト単調時計へ直接比較せず、現在は破棄する。最新値の鮮度判定は呼び出し側が `received_at` を使って行う。頭は HMD 原点、手首はコントローラー由来の点として扱い、画像の頭・手首関節と同一視しない。

## OSCQuery の流れ

1. `OscPoseReceiver::bind_loopback(0)` で受信 socket を作り、実際の UDP port を得る。
2. `OscQueryService::bind(ServiceConfig::loopback(receive_addr))` で loopback HTTP を起動する。HTTP port も OS 選択可能。`serve(shutdown)` をタスクで実行する。
3. `advertise()` が `_oscjson._tcp.local.` に HTTP port、`_osc._udp.local.` に UDP 受信 port を広告する。返された `MdnsAdvertisement` を保持し、`check_health()` で非同期の mDNS 失敗を確認する。drop で登録解除と daemon 停止を要求する。
4. `GET /?HOST_INFO` は `NAME`, `OSC_IP`, `OSC_PORT`, `OSC_TRANSPORT: "UDP"`, `EXTENSIONS` を返す。`GET /` は `/tracking/vrsystem` 以下に head/leftwrist/rightwrist の pose ノードを含む。各ノードは `TYPE: "ffffff"`, `ACCESS: 2`。中間パス・pose パスにも応答し、ライブ座標の `VALUE` は返さない。
5. ユーザーが VRChat の「Allow Sending Head and Wrist VR Tracking OSC Data」を有効にする。文書上は VRChat がこのツリーを見つけて3種類の pose を送信する。Windows の VRChat の OSCQuery 情報は同一マシンのアプリ向けとされている。
6. `OscTarget` を送信 sink と `OscQueryDiscovery` で共有する。discovery は両 mDNS service を browse し、許可範囲の HTTP endpoint へ `GET /?HOST_INFO HTTP/1.1` を送る。`NAME` の既定選択 prefix は `VRChat`。実クライアントで必要なら caller が指定する。mDNS 名や NAME は認証ではない。
7. 宛先は HOST_INFO の実際の IP/port を採用する。UDP 広告だけから送信先を決めない。2秒間隔の再取得と mDNS 更新で変更を確認し、5秒の lease を更新する。再検証開始、service 削除、HTTP 失敗、daemon 失敗では旧宛先を clear する。discovery 停止・drop・lease 失効でも送信は止まる。再検出で復帰する。caller は `step()` のエラーを通知し、必要な再試行を継続する。

HTTP client は tokio socket を指定インターフェースへ bind し、数値 IP にだけ接続する。DNS・proxy・redirect・外部 fallback は使わない。timeout は3秒、HTTP 応答全体は64 KiB、header は8 KiB。Content-Length、接続終了で区切る body、trailers なしの chunked body を扱う。HTTP server は自身の数値 Host または loopback の localhost Host を検査し、Origin 付き request を拒否する。metadata API に CORS 許可を付けない。

9000（VRChat へ）、9001（VRChat から）は**手動 fallback 設定の参考値だけ**である。コードはこれらを既定の宛先にしない。ユーザーが明示的に手動モードを選んだ場合だけ、caller が宛先 policy・有効期限と共に `OscTarget::update` を呼び、必要なら receiver の port を指定する。接続失敗を理由に手動値や外部経路へ自動切替しない。

## bind とプライバシー

PCVR の OSC は loopback 限定。送信は `bind_pcvr`、受信は `bind_loopback` を使用する。IP family は送信 socket と発見 endpoint を合わせる。HTTP と mDNS の interface は `ServiceConfig` で明示する。loopback-only mDNS が VRChat から見えない可能性があり、可視性は実機確認が必要である。可視性改善のために LAN interface を選ぶ場合はユーザーの明示設定と通信範囲の案内を必要とし、自動で LAN へ広げない。

`mdns-sd` の daemon には、広告・browse より前に全 interface 無効化と指定 interface 有効化を順に要求する。ただし現在の依存版は内部で共有マルチキャスト socket を wildcard bind し、初期化時に interface を列挙してから選択コマンドを適用する。**起動時も含め全 OS socket が指定 IP にだけ bind される、という厳密な保証はこの API ではできない。** mDNS の interface 制限と実際の通信はパケット監査が必要。完全な起動時制限には依存側の事前設定 API または別の mDNS 実装が必要。

Quest 単体への送信は `bind_approved(bind, approved: SocketAddr, target, config)` を使う。具体的な local LAN interface と承認済み相手を必須とし、送信時にもその peer IP 以外を拒否する。同じ承認済み IP の port 更新は許容する。LAN 受信も `bind_approved` で具体的 interface と承認済み peer IP を指定する。policy は RFC1918/link-local/IPv6 ULA/loopback の範囲に限定し、wildcard や public IP を許容しない。IPv6 link-local の scope ID を必要とする discovery は未対応。

OSC は認証・暗号化された P2P 接続ではない。mDNS 名や IP は暗号的 ID ではなく、LAN OSC に同等の保護を保証しない。必要に応じて分離した信頼済み LAN を使う。公開 STUN/TURN、signalling、relay、CDN、cloud、analytics、crash upload、音声、録画は実装しない。ブリッジは姿勢や画像をログ出力しない。エラーも pose 値や HTTP 本文を含めない。

## 校正の操作境界

**本アプリのカメラ校正・VR 座標への整列と、VRChat のアバター校正「Calibrate FBT」は別の手順である。** caller の UI は必要な VRChat 側の校正・割当を案内し、その完了前に全自動設定完了と表示しない。

アバター・身長・スケール変更、playspace recenter、Quest 再ローカライズでは座標整列を再評価し、必要なら `OscPoseReceiver::clear()` を呼び、fusion 側の原点や校正を更新する。本ブリッジだけで原点変化を自動判別しない。VRChat 再起動・OSC 再有効化の動的 port は discovery が再検証する。古い座標・古い宛先を使い続けない。

## 検証範囲

単体・loopback テストで確認するもの:

- 前後左右上の移動、右向き yaw 90°、下向き pitch 30°、roll 45°、複合 ZXY、ジンバルロックを含む Euler・pose round trip。
- 1 bundle 内の全 tracker 位置・回転、即時 timetag、ID map、同一時刻検査、Lost policy、送信率制限、有効期限。
- 頭・左右手首の UDP bundle 往復と最新 pose、型・有限値・サイズ・ネスト、不正 datagram の非反映。
- 実際の loopback HTTP による HOST_INFO・tree、Host/Origin 検査、HTTP framing、parser の拒否動作。
- 合成 mDNS event と loopback HTTP による port 再発見、削除、HTTP 障害時の旧宛先破棄。実際のマルチキャスト test は `#[ignore]`。

未検証 / unverified:

- 実 VRChat クライアントとの軸の符号、回転・原点、tracker ID と身体部位の割当。
- 手首 pose の定義、controller・画像関節との offset、HMD 原点と head bone の違い。
- 実際の送信 bundle timestamp の意味・頻度・遅延・時計対応。
- Lost 後の tracker 欠落に対する VRChat IK の挙動と再校正の必要性。
- OSCQuery/mDNS の実クライアント可視性、NAME、port 変更、Windows firewall、起動時を含む interface と WAN 通信監査。
- Quest 単体、LAN OSC、IPv6、実カメラ・GPU・VRChat を含む性能・長時間安定性。
- アバター変更、recenter、再ローカライズ後の校正・通知手順。

再現コマンド（全て offline、専用 target directory）:

```powershell
cargo --offline fmt -p mocap-vrchat-bridge
cargo clippy -p mocap-vrchat-bridge --all-targets --offline --locked -- -D warnings
cargo test -p mocap-vrchat-bridge --offline --locked
```

マルチキャストの実行は環境を確認した後に限る:

```powershell
cargo test -p mocap-vrchat-bridge --offline --locked mdns_advertises_both_actual_ports -- --ignored
```
