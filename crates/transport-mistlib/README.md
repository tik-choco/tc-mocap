# mocap-transport-mistlib

デスクトップ用 mistlib-native v0.8.0-beta.6 の生バイト通信層。Nostr シグナリングと WebRTC データチャネルを使用する。上流で既定有効の ICE+QUIC は無効にする。シグナリングは localhost のリレーを優先し、接続できない場合に公開リレーを試す。旧ゲートは履歴として保持するが、起動を阻止しない。[ADR 0008](../../specs/decisions/0008-mistlib-only-transport.md) を参照。

## API

- `MistlibConfig`: serde 対応。`signaling` は `NostrSignaling`。既定は relays 空配列、kind 25049/25050、TTL 600 秒。公開共通PSKは使用しない。`validate_policy()` は秘密なしでポリシーを検査する。旧設定の `inviteCode` は読み捨て、保存時にも出力しない。
- `with_signaling_secret(&S)` / `config_json()`: owner-only保存の32 byte秘密からHKDF-SHA256（空salt、info `tc-mocap mistlib psk v2`、32 byte）を導出し、base64url文字列をmistlib `inviteCode` とする。mistlib `inviteSalt` は `tc-mocap-v2`。未設定の `config_json()` は失敗する。pinned upstream の **flat JSON** を全項目生成し、`init_with_config` 後、room作成前に `get_config` と完全一致を確認する。空ICE、hop 0、接続上限1〜8、64 KiB、容量0を強制する。容量0はストレージ無効化ではない。
- `generate_room_id()` / `generate_peer_id()`: OS乱数128 bitから `tc-mocap-<32 hex>` / `tcm-pc-<32 hex>` を生成する。
- `MistlibNode::start(config, peer_id, room_id)`: `Result<(MistlibNode, mpsc::Receiver<RawEvent>)>`。同期関数。専用スレッドで初期化し、ローカルroom作成を最大5秒待つ。UIスレッドでは `spawn_blocking` 等を使う。room作成は公開リレー接続成功を意味しない。
- `send(&self, peer_id, delivery, Bytes).await`: 明示した相手への送信を要求し、上流の送信キューへの投入結果を返す。相手での受領確認ではない。空文字・予約ID・自身・未接続相手を拒否する。64 KiB超は拒否する。上流envelopeのオーバーヘッドにより、64 KiBに近いpayloadはさらに上流で拒否され得る。
- `shutdown(&mut self)`: roomを抜け、全接続とシグナリングを閉じ、専用スレッド終了を待つ。Dropも同じ処理。二重shutdown可。プロセス内の同時起動はエラー。新しいroomへの再起動をオフライン統合試験で検証する。
- `RawEvent`: 接続、切断、メッセージ、ローカル通信状態。**未認証**。`Message.delivery: Option<Delivery>` は上流が受信チャネルを公開しないため `None`。配送モードを推測しない。`Debug` はID・バイト内容を出さない。

上位の `LinkedTransport` は [mocap-link v2](../../specs/link-protocol.md) を通して `TransportAdapter` を実装する。`Connected` は署名検証と利用者のSAS承認後だけ発行し、承認済み接続のアプリケーションバイトを変更せず渡す。アプリ側のECDH/AES-GCMは使用せず、WebRTC DTLSの暗号化を使用する。`PeerHandle` は検証済みdevice idであり、同じ端末が再接続した場合は旧セッションを閉じる。下位配送種別が `None` の場合はReliableとして通知する。生フレームに配送種別ヘッダーはない。

- `LinkedTransport::native_v2(...)`: 秘密・承認の保存コールバックを受け取り、実ノードを起動する。Tokio実行環境内で呼び出す。room名はHKDF-SHA256（空salt、info `tc-mocap room v2`、32 byte）のbase64url文字列の先頭22文字。16 byteの再エンコードと同一ではない。
- `LinkedTransport::with_raw(...)` / `with_raw_v2(...)`: 有界 `RawEvent` / `RawSend` チャネルを注入する試験用経路。後者は秘密の保存コールバックも受け取る。呼出元がroomの破棄と再構築を担う。
- `open_invite` / `close_invite` / `invite_url`: 単回使用の120秒招待。URLは保護されたQR描画経路専用。状態APIにはtokenを含めない。
- `pairing_state` / `link_status`: 保留SAS、承認済み公開鍵の指紋、接続状態とローカルシグナリング状態。
- `approve` / `reject` / `revoke`: 保留接続ごとの承認・拒否、端末の失効。`ApprovalStore` が保存成功を返すまでacceptedを送らない。失効時は新しい秘密を先に保存し、次に承認を削除して保存する。途中停止で旧PSKのまま失効成功になる状態を避けるためであり、承認保存が失敗すると未削除の承認と未配布の新秘密が残る場合がある。その場合は失敗を返して全リンクを停止する。両保存が成功した後、残る承認済み接続だけに署名付きローテーション制御を送り、失効端末には署名付きcloseだけを送る。150 msの送信猶予後、旧roomを破棄して新しい秘密で再初期化する。受領ACKはないため、切断中・更新失敗の端末はQRで再ペアリングする。保存・再構築失敗時は全リンクを停止し、旧秘密へのフォールバックは行わない。

pinned upstreamの `native_l0::set_config` は共有設定の置換だけであり、既存roomの `NostrSignaler` が所有するPSKを更新しない。`build_session_context` が設定を複製して新しいsignalerを作るため、鍵変更はroom再構築を必要とする。専用スレッド上で `leave_room_id` をTokio外から呼ぶとpeer/signalerのteardown完了まで待つ。この境界を越えてから再初期化し、旧イベントではローテーション待機を解除しない。

リンク状態は最大8接続、再接続レート履歴は最大64件。接続ごとの未認証メッセージは10秒に8件、同じpeer idの接続開始は10秒に4回まで。未登録peerからのバイトを無視し、下位切断で対応する鍵と保留状態を破棄する。認証失敗では招待を即座に閉じる（共有MAC失敗上限による終了を状態APIにも反映するための保守的処理）。有界受信キューが満杯の場合、Reliableセッションを閉じ、最大8件の切断通知を優先して後送する。

リンクから生通信への出力チャネルは128件。満杯時のUnreliableレコードは最新1件を捨て、接続を維持する（この上位チャネルには最古レコードを取り除くAPIがない）。下位 `MistlibNode` のUnreliableキューは最古を破棄する。Reliableの投入失敗はそのリンクを閉じる。PCから端末への製品制御はReliableを使用する。

`GATES` は過去の診断表示との互換性のため保持している。アプリケーションは `MistlibNode` の未認証バイトを直接protobufへ渡してはならない。

## キュー・接続失敗

Reliable / Unreliable は各32件、送信中は最大1件。Reliable満杯は `QueueFull`。Unreliable満杯は同モードの最古を取り除き、その送信呼出しに `Superseded` を返す。2種類を交互に処理する。上流送信エラーは `SendFailed`、停止中の待機要求は `Stopped`。上流自身のキューに入った送信は、この層から取り消せない。

内部イベントと外向きイベントは各128件。受信コールバックをブロックしない。配送種別不明のため、受信オーバーフロー時は黙って継続せずセッションを終了する。可能なら `EventQueueOverflow` を通知し、最大5秒後に終了する。**Receiverの閉鎖もエラーとして扱う**こと。最初の直接接続、または全接続喪失後の回復を30秒待ち、相手不在なら `PeerConnectionTimeout` と停止を通知する。別通信へのフォールバックはない。

## 直接経路についての静的確認と限界

`try_send_message_in_room` は8192件の上流キューを介し、L1/overlay送信に入り、送信時の失敗はログに留まる。そこで本層は `send_message_direct` を選び、送信直前に専用room内の接続状態が `connected` か確認する。このAPIは `overlay.wrap_data` 後に `WebRtcTransport.send` を呼び、送信キューへの投入エラーを返す。接続済み相手は `RoutingTable.get_next_hop` で優先され、通常はその相手に直接送る。空IDを渡さないのでbroadcast分岐を利用しない。

**ただし名称がdirectでも、上流は経路表を参照する**。接続確認と経路解決は原子的ではなく、切断と第三者からの経路学習が競合した場合の「別next hopを選ばない」保証は現APIでは実現できない。完全な保証には、上流にroom指定・overlay経路探索なしの原子的直接送信APIが必要である。hop 0 は初回next hopの選択を禁止せず、悪意ある受信envelopeのhop値による上流転送も停止しない。これはv2でも残る経路制約である。

受信は専用roomの `EVENT_RAW` と、現時点で直接接続している元送信者だけを通す。`EVENT_OVERLAY` はアプリ用生バイトではないため無視する。ただしこれは「中継されたRAW」の識別フラグではない。上流が直前ホップ・envelope hop値・配送モードを除去してからコールバックするため、直接隣接peerのIDを偽装した中継RAWを区別できない。v2は接続開始時と制御を署名検証するが、アプリケーション各フレームには追加署名・暗号化を行わない。

空ICEはサーバー反射候補/TURNを使わない設定であり、全NICのhost候補が私設LANのみであることを証明しない。公開IPv6・VPN・mDNS解決先、選択されたICE pairを監視するAPIはない。実機の経路・パケット監査は未検証。

保存APIとmedia-track APIを呼ばない。上流は一時ディレクトリ内の共有ブロックストア・metadataを初期化し、storage protocol受信処理も持つ。容量0でも停止スイッチではない。専用プロセスでも他のmistlib利用者と同じ一時storeを共有し得るため、既存ブロック応答の完全停止は未実装。shutdown後も上流runtime、idle worker、storage singletonはプロセスに残る。アプリ側による同プロセス内の独立したmistlib操作は禁止する。

## 検証

```powershell
cargo --offline fmt -p mocap-transport-mistlib
cargo clippy -p mocap-transport-mistlib --all-targets --offline -- -D warnings
cargo test -p mocap-transport-mistlib --offline
cargo check -p mocap-desktop --offline
```

通常テストの `offline_two_process_echo` は、127.0.0.1のWebSocketシグナリングrelayを立て、同じtest executableのignored helperを別プロセスとして起動する。relayはシグナリングJSONのみを中継する。Tokioでpeer側を制御し、relayの各接続はtokio-tungsteniteが再公開するblocking tungsteniteを専用スレッドで扱う。futures依存の追加とcargoの再入実行を避ける。Reliable/Unreliable echo、未接続/空ID/巨大送信の拒否、singletonと再起動を確認する。`start_loopback_test` は数値portだけを受け取り、必ず `ws://127.0.0.1:<port>` を生成する。通常のserde製品設定でWebSocketモードを指定することはできない。

公開リレー試験は自動実行しない。手動で2つの端末/プロセスを同じLANに置き、専用の32 byte乱数秘密とそこから導出したroomを共有する。両プロセスに `MOCAP_NOSTR_TEST_SECRET`（秘密のbase64url表記）を設定する。秘密をログ・履歴・公開ファイルへ保存しない。次のコマンドは意図的に外部シグナリングを行う。

```powershell
# echo側（roomは秘密から導出した専用値へ置換する）
cargo run -p mocap-transport-mistlib --offline --example peer -- nostr <room-id> tcm-pc-echo
# テスト側。環境変数を設定してから実行する。
$env:MOCAP_NOSTR_TEST_ROOM = '<room-id>'
$env:MOCAP_NOSTR_TEST_PEER = 'tcm-pc-echo'
cargo test -p mocap-transport-mistlib --offline --test native public_nostr_echo -- --ignored --exact --nocapture
```

公開Nostr、スマートフォン/PWA相互運用、実LANのICE選択、ネットワーク変更、WAN遮断、パケット採取、2時間連続運転は未検証。

