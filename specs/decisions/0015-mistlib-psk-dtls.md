# ADR 0015: 秘密PSKによるmistlibシグナリングとDTLS

- 状態: 採用（2026-11-14）
- 置換対象: ADR 0008の公開namespace、mocap-link v1のECDH・AES-GCMレコード層
- 関連: [link protocol v2](../link-protocol.md)、[プライバシー境界](../privacy.md)

## 決定と理由

PCごとに暗号学的乱数32 byteの秘密Sを生成し、所有者限定の`signaling-secret.bin`へ保存する。
通常の`config.json`、設定表示、ログへ含めない。mistlibの設定はノード全体で共有されるため、
端末ごとのPSKは使わない。HKDF-SHA256（空salt、32 byte出力）のinfoを分離し、
`tc-mocap mistlib psk v2`からinvite code、`tc-mocap room v2`からroomを導出する。
invite saltは`tc-mocap-v2`、invite codeは出力全体のパディングなしbase64url、
roomは別出力のbase64urlの先頭22文字とする。roomは文字列であり、16 byteの正規base64urlとして再解釈しない。

QRのfragmentにはS・PC peer ID・PC公開鍵・単回token・120秒期限を入れる。
Sは32 byteで、PSKとroomを別々に格納するより短く、同じ導出を両実装で検証できる。
読み取り直後にfragmentを履歴から削除し、承認後の再接続記録にのみSとPC鍵pinを保存する。
QR期限はペアリングtokenの期限であり、Sを自動失効させない。QRの秘密は共有してはならない。

長期ECDSA P-256鍵、両者のnonce、room、peer IDを結合した署名、単回tokenのMAC、
共有PcAuthority、6桁SAS、PCでの明示承認は維持する。resumeも毎回nonceと両者の署名を検証する。
アプリのECDHとAES-GCM・カウンタを除去し、承認後はEnvelope全体を変更せずデータチャネルへ渡す。
最大65,536 byte、Reliable/Unreliableの選択、承認前の上位配送禁止を維持する。
リンク制御はprotobufでは不正な先頭ゼロで区別し、状態・終了・鍵更新も署名でセッションへ結合する。
v1は未公開のため互換モードを残さない。旧承認を復元せず、PWAは再ペアリングを案内する。

## 固定版ソースの確認と再初期化

確認対象はmistlib `0f5fd9e18a6a154fa8b826fd9a8c2fed8d8980a8`。
`mistlib-core/src/signaling/nostr/crypto.rs`の`InvitePskCrypto`は一時identity間ECDHと
招待秘密をsaltにしたHKDFからAES-GCM鍵を作る。`codec.rs`のscope/discoveryも同じ招待秘密に依存する。
一時identityだけでは送信者を認証できないが、秘密PSKがあればリレーはSDP・DTLS fingerprintを改ざんできない。
この認証されたfingerprintに基づくDTLSをアプリデータの機密性・完全性の境界とする。

nativeの`set_config`は保存設定の上書きのみである。初期化時に設定を複製して作った
NostrSignalerの`InvitePskCrypto`は更新されないため、稼働中の再鍵設定として使用しない。
旧roomのleave・peer切断・signaling終了と専用threadのjoinを完了してから、
新しい設定でinit・有効設定照合・新roomへのjoinを実行する。

## 失効

失効は承認削除とS更新を伴う。まず新S、次に承認削除の順で保存し、両方の成功後に、まだ承認されている接続済み端末へ
旧認証済みチャネル上の署名付き制御メッセージで新Sを渡す。その後旧ノードを終了して再初期化する。
端末は新Sを保存してから新roomへ再接続し、再び長期鍵でresumeを行う。
未接続、保存失敗、通知を受信できなかった端末は新しいQRが必要になる。通知送信は端末での受信保証ではない。
保存・再初期化の失敗時に旧秘密のまま接続を継続してはならない。旧招待と保留接続も破棄する。
新Sだけの保存後に中断した場合、次回起動は旧端末が知らない新scopeになる。承認削除だけを先に保存して
旧Sで再起動する状態を避けるための順序であり、途中失敗時は残る端末もQRを読み直す場合がある。

## 残存リスク・代替

- 現在のSを持つ端末またはQR取得者がシグナリングリレーも制御すると、他端末のDTLSを中間者攻撃できる。
  長期鍵署名とSASは未承認端末の登録を防ぐが、署名の単純転送を伴うDTLS中間者攻撃を防ぐ追加レコード暗号は無い。
- 秘密を知らない第三者は同じシグナリングscopeへ参加できない。一方、同じPCのSを持つ端末間の
  overlay転送は理論上残る。`hopCount: 0`、送信前の直接接続確認、受信senderの直接接続確認を維持する。
  経路表参照と送信の原子性、直前hop通知は上流課題のままである。
- 空ICEは公開STUN/TURNを使わない設定であり、選択ICE pair・NIC・VPN・公開IPv6を含むLAN限定の実証ではない。
  storage容量0もstorage protocolの完全停止を意味しない。
- リレーには時刻・サイズ・配送メタデータが見える。秘密のないリレーにSDP平文を渡さない。
  侵害端末・侵害静的配信元・通信妨害は保証範囲外。

端末ごとのPSKは現上流APIでは採れない。v1レコード暗号の維持は上記の共有秘密リスクを減らすが、
重複する毎フレーム処理を除去する。レコードヘッダー10 byteとGCM tag16 byte、
合計26 byte/frameを削減する。DTLSとmistlib自身のオーバーヘッドは残る。CPU削減値は実測なしに主張しない。

## 検証範囲

共有合成ベクトル、Rust/PWA状態機械、偽raw接続、stdio相互運用を対象とする。
実スマートフォン・公開リレー・実LAN経路・パケットキャプチャは未検証。
