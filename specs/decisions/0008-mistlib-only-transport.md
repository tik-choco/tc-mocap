# ADR 0008: mistlib のみを使う端末通信

- 状態: 一部置換（2026-11-14）。公開namespace・アプリECDH/AES-GCM・SDP秘匿性の記述は [ADR 0015](0015-mistlib-psk-dtls.md) が置換する。以下は2026-10-07時点の決定を保存した履歴。
- 置換対象: [ADR 0004](0004-transport-backends.md)、[ADR 0005](0005-local-https-and-pairing.md) の端末通信・配布経路に関する決定
- 関連: [link protocol](../link-protocol.md)

## 決定

スマートフォンPWAとデスクトップの通信はmistlib WebRTCデータチャネルのみとする。PWAは公開静的HTTPSホストから配信し、PCはLANにHTTP/WSS APIやCA配布リスナーを公開しない。管理UI/APIは127.0.0.1に維持する。旧CA信頼設定・LAN HTTPペアリングを廃止し、端末とPCの認証・承認・E2E暗号化はmocap-linkを境界とする。relay、room、peer id、共有invite namespaceの一致は認証ではない。

Nostr公開relayとmistlib既定relay-list取得をシグナリングに限って許可する。ファミリーのnamespaceを既定とし、relay list、salt/code、kind、TTLを設定可能にする。relayにはroom id、peer id、SDP（LAN候補アドレスまたはmDNS名を含む）、タイミング等のメタデータが露出し得る。公開namespaceは資格情報ではなく、秘匿を約束しない。関節・画像・校正・設定等のアプリケーションpayloadはrelayへ送らず、linkで認証・暗号化したrecordを直接WebRTC経路に送る。

`iceServers: []`、`hopCount: 0`、接続数最大8、メッセージ上限65,536 byteを明示し、init直後の有効flat設定を全項目照合してからjoinする。STUN/TURN、外部データrelay、CDNによる実行時モデル取得、analytics、crash uploadは利用しない。音声取得・media track登録・既定録画は行わない。接続不成立はエラーを返し、別経路へフォールバックしない。

WebSocketシグナリングはオフライン診断のみに残し、数値の127.0.0.1 portからURLを生成する。製品設定はNostr固定であり、任意の外部WebSocket URLを許可しない。

## 理由・代替

公開静的PWA配信と公開シグナリングを使い、PCへのLAN HTTPアクセスとCA導入を不要にする。旧認証付きLAN WSSは認証とLAN制御を実装済みだったが、利用者のCA信頼設定を要した。シグナリング攻撃者を信頼せず、linkの端末間鍵認証とrecord暗号化でアプリケーション境界を保つ。mistlib以外の端末通信バックエンドへの自動切替は設けない。

## 残存リスクと実装境界

旧ゲートの不合格・未確認項目は起動を阻止しないが、未解決の技術的制約が解消されたとは扱わない。

| 制約 | 対処・残課題 |
|---|---|
| storage engineの無条件初期化、storage protocol処理 | 保存APIを呼ばず容量0とする。通常payloadを保存しないが、容量0はOFFではない。一時storeに既存ブロックがある場合の応答を禁止する上流opt-in制御は未実装。E2Eは既存storeの応答を止めない。 |
| overlayコードが常設、hop0も転送OFFではない | 明示相手と直接接続を確認し、`send_message_direct` の結果を返す。上流の通常queued L1送信とbroadcastは呼ばない。第三者のhop値による上流転送と、切断競合時のnext-hop再選択を完全停止するAPIはなく、残課題。 |
| 受信RAWの直前hop/relay flagなし | 専用roomに限定し、元送信者が直接接続中の場合だけ上位へ渡す。RAWとOVERLAYの区別だけでは中継を証明できない。各recordはlinkで認証する。 |
| 受信データチャネルのdeliveryなし | `RawEvent.Message.delivery` をNoneとして欠落を明示する。偽のReliable/Unreliable判定を作らない。linkのchannel整合検証には上流の配送モード通知または契約調整が必要。 |
| 選択ICE pair/NIC/IP認可APIなし | 空ICEによってSTUN/TURNなしのhost候補に限定するが、公開IPv6/VPN/他NIC/mDNS実宛先のLAN判定は別途必要。E2Eでデータの秘匿・真正性は守れても、LAN限定を証明できない。パケット監査は未実施。 |
| process singletonと上流idle worker/store残留 | 本層で同時起動を拒否する。専用roomをleaveしてshutdown、専用threadをjoinする。同プロセスの他mistlib利用を禁止する。上流runtime/store自体はプロセス終了まで残る。 |
| 受信/送信キューと未接続 | 本層のReliable満杯はエラー、Unreliableは最古を破棄して呼出元へ通知。受信あふれ・30秒の直接接続不成立はセッション終了、Receiver閉鎖もエラー扱い。 |

`send_message_direct` は内部で `overlay.wrap_data` と経路表を使う。接続中の相手は経路表で優先されるが、接続確認と実送信は原子的ではない。そのため「絶対に別のnext hopへ送らない」という強い契約は現在の公開APIだけでは保証できない。room指定かつoverlay探索なしの直接送信APIを上流の独立変更として要求する。link暗号化はこの不足を隠す根拠にしない。

## 検証状態

設定のflat parser/readback、乱数ID、キュー方針、イベント変換は単体試験対象。ループバックWebSocket relayと別プロセスpeerによるオフラインecho・再起動は統合試験対象。

公開Nostr、PWAとnativeの実LAN相互運用、実際のICE pair、ネットワーク変更、WAN遮断、パケット監査、長時間運転など、**実ネットワーク挙動は全て未検証**。実施結果は測定後に記録し、本ADRから実測の成功を推定しない。

