# プライバシー境界と検証

保証する範囲は「本製品は映像・中間データを外部へ送らない」である。撮影・推論・校正データの通信先は、利用者が承認し、鍵を検証した同一ローカルネットワーク内の処理PCに限定する。PC直結カメラはPC内で処理する。骨格座標、校正情報、端末識別情報も保護対象であり、画像を含まないことは外部送信の許可にならない。

最終トラッカー姿勢はローカルOSCでVRChatに渡され、アバターの動作に反映される。その後のVRChat自身の通信はこの保証に含まれない。「カメラ由来の情報が一切インターネットに出ない」とは保証しない。OS、ブラウザ、侵害された端末の独立した通信も本製品だけでは制御できない。この説明を初回案内とREADMEに掲示する。

## 通信構成

スマートフォンとPCはmistlibのWebRTCデータチャネルだけで通信する。
`iceServers: []` とhost candidatesを使用し、公開STUN/TURN・アプリケーションデータの中継・
外部経路へのフォールバックを禁止する。許可する外部通信は静的HTTPS PWA配信、Nostrシグナリング
リレーおよびリレー一覧取得、下記の固定USB資産取得。関節・画像・校正・設定はシグナリングへ載せない。
PCはLAN HTTP/WSS・CA配布・HTTPペアリングを公開せず、管理UIは127.0.0.1だけに置く。

- 利用者が選択したVRMアバターは所有者専用ファイルとしてPCにのみ保存し、管理画面でのみ読み込む。
  mistlibのストレージや外部ネットワークへ公開せず、アバターファイルをVRChat/OSCへ送らない。
  削除APIを用意し、デモの保存領域は通常利用と分離する。[ADR 0011](decisions/0011-vrm-avatar-preview.md)

[link-protocol.md](link-protocol.md) v2ではPCごとの秘密Sから導出したPSKでmistlibシグナリングを保護し、
SDPのDTLS fingerprintを認証する。アプリケーションの秘匿・完全性はWebRTC DTLSが担う。
PC鍵pin・長期鍵署名・単回招待・SAS承認に成功した接続のprotobufだけを上位へ渡す。
アプリ独自のECDH・AES-GCMレコード層は廃止する。room/peer IDだけで承認しない。
承認は永続化成功後に通知する。秘密鍵・S・承認記録は所有者専用ファイルで保存し、通常設定やログへ出さない。
失効時はSを更新し、接続済みの承認端末へ認証済みチャネルで通知後、mistlibを再初期化する。
未接続・更新通知を受け取れなかった端末は新しいQRで再ペアリングする。v1の承認は移行しない。

mistlibの現在のAPIでは選択ICE endpointや実際のrelay flagを観測できないため、経路表示は
`unknown`。設定制約は実パケット監査の代替ではなく、実LAN/WAN・VPNの確認は未検証。
上流のdirect送信にも経路表参照が残り、overlay hopを原子的に禁止するAPIと、storage protocolを
完全停止するAPIが無い。[transport-mistlibの制約](../crates/transport-mistlib/README.md) を参照。
リレーは時刻・サイズ・配送メタデータを観測できるが、秘密を持たないリレーは暗号化されたSDPを読めない。
現在のSを持ち、シグナリングリレーも制御する者は他端末のDTLSを中間者攻撃できる。
同じPCの承認端末によるoverlay転送の可能性も残る。hop0と送受信の直接peer確認を維持する。
WAN遮断時に初回発見が成功するとは保証しない。失敗時はUIにエラーを表示し、代替経路を使わない。

## 固定モデル・実行環境の取得

[ADR 0009](decisions/0009-model-auto-download.md) に基づき、PCは不足するUSBモデル・DLLを起動時の
バックグラウンド処理で取得する。同意クリックは不要。取得先は `www.nuget.org`、`globalcdn.nuget.org`、
`download.openmmlab.com` のHTTPSのみで、[models/artifacts.json](../models/artifacts.json) に固定した
ファイルとファイル別のリダイレクト先だけを許可する。ホスト全体への任意アクセスは許可しない。
アーカイブ・展開ファイルそれぞれのサイズとSHA-256を検証し、確認済みのファイルだけを配置する。
これはファイル取得であり、観測・画像・座標・設定・テレメトリーの外部送信機能を持たない。
HTTPSの接続先には通常の要求メタデータや送信元IPが見える。

`--no-download` / `auto_download_models: false` はこのネットワーク取得を無効化する。
オフラインの `node scripts/install-usb-models.mjs --from <archive-dir>` と配置済み資産の利用は可能。
取得処理は撮影・OSC経路から独立し、失敗しても管理UIやスマートフォン経路を止めない。
進捗と再試行は管理UIに表示する。通常ログは資産名・バイト数・理由コードのみで、観測や秘密を記録しない。
学習データの利用条件と重み再配布条件は未検証であり、自動取得は権利の許諾を意味しない。

PWAのモデルはPagesビルド時にSHA-256固定で取得し、静的サイトに同梱する。
端末実行時は同一オリジンから読む。重み・DLL・生成WASMはリポジトリに含めない。
外部ホストからの実ダウンロード、起動時の実通信とパケット監査は未検証。

## データ分類

VMC骨格出力は既定OFFで `127.0.0.1:39539` に送る。管理UIで明示承認したprivate LAN/ULAの
完全一致IP・portも許可し、承認は起動ごとに必要。`Purpose::VmcOutput` はQuest承認と独立し、
公開IP・link-local・中継への送信やフォールバックを拒否する。VMCのUDPには暗号化・受信者認証は無い。
映像・アバターファイルは送らず、骨格出力を保存・ログ出力しない。緊急停止はOSCとVMCの双方を止める。

`mocap-privacy-policy::DataClass` は次の分類を持つ。

| 分類 | 内容と扱い |
|---|---|
| `RawVideo` | 生画像・切り出し画像。既定モードで端末外に送信しない |
| `EncodedVideo` | 圧縮映像。端末ごとの明示同意と暗号化された認証済みLAN経路が必要 |
| `Keypoints2D` | 必要な人体2D関節座標。認証済み処理PCに限定 |
| `CalibrationFeatures` | ボード角点等の校正特徴。認証済み処理PCに限定 |
| `TimeSync` | 時計同期情報。認証済み処理PCとの交換 |
| `Health` | フレーム頻度・キュー深さ等の品質情報。認証済み処理PCとの交換 |
| `TrackerPose` | 最終OSCトラッカー出力。PCVRはloopback、単体Questは明示承認したLAN宛先 |
| `HeadWristInput` | 頭・手首の入力姿勢。ローカル追跡処理用 |
| `DiagnosticsNumeric` | 必要最小限の数値集計。座標や画像を含めず、外部アップロードしない |
| `PairingSecret` | 期限付き・単回招待や認証の秘密。通常ログと診断出力に含めない |

分類は送信許可そのものではない。映像以外の分類も宛先・認証・用途の検証を通す。顔画像、サムネイル、外観特徴、セグメンテーションのための例外送信経路は設けない。音声の分類・取得経路も設けない。

## 処理モード

| モード | 端末内の処理 | LAN通信 | 切り替え |
|---|---|---|---|
| `KeypointsOnly`（既定） | 撮影、2D推論、必要な校正特徴検出 | 関節座標、校正特徴、時計、品質情報。生画像・圧縮映像は禁止 | 新しいセッションの初期値 |
| `LanVideo` | 撮影、低遅延符号化 | 暗号化された映像を認証済み処理PCへ。宛先制限は緩和しない | 端末自身の明示操作による、その端末の同意が必要 |

`ProcessingMode::allows` は映像分類の許可を判定し、`DeviceProcessingMode` は現在の端末モードを保持する。`DeviceProcessingMode::change` は同一端末の `DeviceSideConsent` を必要とし、他端末の同意を拒否する。PC設定から直接モードを書き換えるsetter、性能に応じた自動切り替え、暗黙の映像フォールバックは提供しない。端末が遅い場合は解像度・推論頻度の調整または停止を通知する。

`DeviceSideConsent::from_authenticated_device_input` は、認証済み端末から利用者の明示選択を受け取ったハンドラー専用の信頼境界である。PC管理画面、既定設定、性能調整のコードから呼び出してはならない。Rustの型だけでは入力の発生元を証明できないため、呼出し元の監査が必要である。同意型はフィールド非公開・非Deserialize・非Cloneで、適用時に消費する。保存済み設定だけで新しいセッションを映像モードにしない。

## 不変条件と実装箇所

| 不変条件 | 実装または呼出し側の責務 |
|---|---|
| 観測できるストリーム宛先は認証済みLAN peerのみ | `mocap-privacy-policy::Policy::authorize` の `DeviceStream`。`PrivateLan`、`LinkLocal`、`UniqueLocalV6` のみ許可。loopback、CGNAT、documentation、global、multicast、unspecifiedを拒否。認証済みsessionの実endpointと一致を要求 |
| 名前・IP・自己申告IDだけでは認証しない | `AuthorizedPeer::from_authenticated_session` は、ペアリング層で承認済み鍵・session・endpointを検証した後だけ呼ぶ。鍵検証・失効・招待期限は [link-protocol.md](link-protocol.md) に従う呼出し側の責務 |
| 映像分類は既定モードで送信禁止 | `ProcessingMode::allows`、`DeviceProcessingMode::change`、`Policy::authorize_data`。モードとpeerの端末IDも一致させる。送信キューへ入れる前に呼ぶ |
| 公開・リレー・overlay経路に切り替えない | `Policy::revalidate` はリレーを拒否し、観測された宛先を再判定。認証endpointが変われば再認証が必要。失敗時は通信を止め、利用者にエラーを表示する |
| HTTP管理はloopbackだけでlistenする | `Policy::new` と `Policy::authorize` の `LocalHttpServerBind`。本アプリの管理HTTPは127.0.0.1だけ。汎用policy型はloopbackまたは選択済みLAN IPを判定する。`0.0.0.0`、`::`、globalは禁止。HTTP以外のソケットも呼出し側で同じインターフェースを選択する |
| PCVR OSCはloopbackのみ | `Policy::authorize` の `OscPcvr` |
| 単体Quest OSCは明示承認したLAN宛先のみ | `Policy::approve_standalone_quest`、`revoke_standalone_quest`、`authorize` の `OscStandaloneQuest`。OSCには認証済み暗号化ストリームと同じ保護を保証しない |
| mDNSは発見だけに用いる | `Policy::authorize` の `MdnsDiscovery` は `224.0.0.251` / `ff02::fb` の5353番のみ許可。発見結果を `AuthorizedPeer` に変換しない。送信元インターフェース・IPv6 scope・hop limitはソケット実装で指定する |
| IPv4-mapped IPv6で制限を回避できない | `mocap-privacy-policy::classify` は `::ffff:a.b.c.d` の埋め込みIPv4を分類する。peer endpoint比較ではIPv6 scope IDも含める |
| 発見のみでは撮影しない | `mocap-camera-registry::Registry::register` は `Discovered` に登録するだけ。`State::allows_capture` は明示的な認可・warmup開始後のみtrue。撮影の開始・停止は呼出し側が実施 |
| 再接続を直ちに追跡へ投入しない | `Registry::apply` の `Reconnected` は新sessionで `Authorized` へ戻す。warmup、時計同期、校正、検証を再実施。`ValidationPassed` はnetwork・session・epoch・clock・calibration profileの全検証結果と現在の識別情報の一致を要求 |
| 移動・無効化されたカメラは寄与しない | `Registry::apply` の `GeometryChanged`、`ValidationFailed`、`Lost`、`UserSuspend`、`Revoke` と `Registry::weight`。再校正中・切断・停止・拒否は即0。`Active` は既定1秒のsmoothstepで参加、`Degraded` は重みを下げる |
| 通常ログに座標・画像・招待秘密・SDP全文・私有鍵を含めない | `mocap-privacy-policy::redact::Secret` のDebug/Displayは `[redacted]`。`redact_sdp` は媒体数・candidate数だけを返す。生データの直接ログ出力を禁止する。ラッパーはメモリ消去を保証しない |
| 公開STUN/TURN・アプリケーション中継・クラウド処理・分析・自動クラッシュ送信は禁止。静的PWA配信・Nostrシグナリング・固定USB資産取得だけを許可 | 呼出し側の通信初期化・依存設定・配布物監査が必要。資産取得は専用のURL・サイズ・SHA制約で行う。policy crateのアドレス判定だけで全依存の通信を監視するものではない |
| 音声なし、録画・動作ログは既定無効 | 撮影側は `audio: false`。保存機能は明示操作・保存先選択・停止・削除を必要とする。両crateは音声取得・録画・保存・アップロードの処理を持たない |
| PCはオフラインで起動可能、WANへのポート公開なし | PC資産は初回自動取得またはオフライン配置。取得済みモデルでUSB推論が可能。PWAの初回取得とNostrによる発見は外部接続を必要とし得る。固定資産取得以外の更新は別の明示操作。UPnP/NAT-PMPは使わない。実際の配布物・起動経路の監査が必要 |

policy crateはリンク暗号、鍵検証、DNS解決、OSのインターフェース列挙、VPN検出、ファイアウォール操作を実装しない。`Policy::authorize` に実際の接続先IPを渡し、`revalidate` にバックエンドが観測したリレー有無を渡す必要がある。LAN形式のIPだけで信頼関係や同一物理LANを証明してはならない。ネットワーク変更では新しいローカルインターフェース選択も必要になる。

camera registryのイベントと `ValidationEvidence` は検証器の信頼済み結果である。端末メッセージのbooleanをそのまま検証済みとして渡してはならない。重み0のカメラは診断画面に表示してよいが、統合へ投入しない。時計異常で同期をやり直す場合は `Lost` を経て新sessionで再参加させる。

## 管理プレビュー

管理プレビュー `GET /api/admin/preview` は、利用者が画面を開いている間だけ関節・トラッカー・
校正済みカメラ・VR姿勢と最新2D検出をループバックへ返す。スナップショットはメモリ内のみ、
`no-store`、通常ログ・ファイル保存・外部送信なし。要求が2秒途絶えると生成を停止する。
`--demo` は合成真値を追加するが、通常データ領域から分離し、実VR入力とOSC出力を無効にする。

## 自動テストの対象

- アドレス分類の各prefix境界、documentation範囲、IPv4-mapped IPv6。
- すべての `Purpose` の許可・拒否、mDNS group/port、選択していないbind先、OSC承認の失効。
- 未認証peer・endpoint不一致・scope ID変更・リレー・LAN外への経路変更の拒否。
- 既定モードの映像拒否、端末ごとの同意、他端末の同意とモードの流用拒否。
- 秘密のDebug/DisplayとSDP要約に生データが残らないこと。
- 正常参加、再接続の全検証、古いsession/epoch/clock/profileの拒否、移動・再校正・検証失敗。
- 32台の合成カメラ、登録/接続/寄与数、独立した離脱、即時除外、滑らかな重み、無効イベントと時刻境界。

## 実ネットワーク監査（すべて未実施）

| 監査 | 確認する内容 | 状態 |
|---|---|---|
| WAN接続あり/なし | 起動・初回利用・推論・校正を双方で実行し、外向き通信が静的配信・Nostrシグナリング・固定資産取得の許可範囲だけであり、アプリケーションの外部フォールバックがないこと。`--no-download` の資産取得停止も確認 | 未実施 |
| DNS | 通常利用、偽応答、DNS rebinding、解決先変更で許可外へ接続せず、Host/Origin検証と実IP再判定が働くこと | 未実施 |
| IPv6 | global宛先拒否、ULA/link-localの実接続、scope ID、mapped IPv4、選択インターフェース以外へのlisten/送信がないこと | 未実施 |
| VPN/overlay | LAN形式IPを使うVPN、CGNAT、リレー、複数NIC構成で未承認の経路を使わないこと | 未実施 |
| 切断・再接続 | Wi-Fi切断、モバイル回線への変更、ICE restart、endpoint/session/epoch/時計変更で通信停止・再認証・再校正検証が働くこと | 未実施 |
| ペアリングと失効 | 秘密がquery・Referer・通常ログに残らず、期限・単回使用・鍵失効・未認証パケット拒否が実経路で働くこと | 未実施 |
| OSC/mDNS/loopback HTTP/WebRTC | 必要なNICだけにbindし、PCVR loopback・単体Quest allowlist・mDNS scope・ローカル管理API制約を満たすこと | 未実施 |
| 配布物・ログ・保存 | 固定資産取得以外の外部モデル取得・自動更新、音声・分析・クラッシュ送信・既定録画がなく、通常ログ・例外経路に画像・座標・秘密が残らないこと | 未実施 |

実カメラ、GPU、Quest、VRChatによる確認とパケットキャプチャの結果は未検証であり、合成データの単体テストを実機監査の代替としない。
