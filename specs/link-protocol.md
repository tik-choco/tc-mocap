# mocap-link v2

秘密PSKでシグナリングを保護したmistlib WebRTC上の認証・承認プロトコル。
[ADR 0015](decisions/0015-mistlib-psk-dtls.md) によりv1のECDH鍵交換とAES-GCMレコード層を廃止する。
アプリデータの機密性・完全性は、PSKで認証されたSDP fingerprintに基づくDTLSが担う。
任意の未認証transport上で安全に使用できる暗号化プロトコルではない。

## 下位層とプライバシー

PWAは公開静的HTTPS配信、管理APIは127.0.0.1のみ。mistlibは空ICE、hopCount 0、
storage容量0、最大8接続、65,536 byte上限とし、初期化後の有効設定を検証する。
STUN/TURN、外部データrelay、別経路へのfallback、音声、既定録画は禁止。
Nostrリレーとrelay-list取得はシグナリングのみで、画像・関節・校正・設定payloadを載せない。
送信先と受信senderが直接接続中であることを確認する。room/peer IDだけで承認しない。
S、PSK、招待URL/token、SDP全文、私有鍵、画像、関節を通常ログへ出さない。
秘密を含む型のDebugはredacted固定表記とする。

空ICEはLAN限定の実証ではない。選択ICE pair/NIC/直前hopの通知不足、storage完全停止APIの不足、
同じPCの秘密保持者間のoverlay転送可能性は残る。実経路は別途監査する。

## 秘密と導出

PC初回起動で乱数32 byteのSを生成し、所有者限定のsignaling-secret.binへ保存する。
長期ECDSA P-256鍵はPCでPKCS#8、PWAでWebCryptoの非extractable鍵として保存する。

```text
psk = HKDF-SHA256(ikm=S, salt=empty,
                  info=utf8("tc-mocap mistlib psk v2"), length=32)
room_bytes = HKDF-SHA256(ikm=S, salt=empty,
                         info=utf8("tc-mocap room v2"), length=32)
invite_salt = "tc-mocap-v2"
invite_code = base64url(psk)
room = base64url(room_bytes)[0..22]
```

HKDFはExtractとExpandの両方。roomは22文字であり、raw16 byteの正規base64urlとして再解釈しない。
mistlibはさらにsalt/codeから内部招待秘密を導出する。設定がノード全体に及ぶためSはPC単位。
稼働中のset_configだけではsignalerを再鍵設定できず、更新には終了と再初期化が必要。

公開鍵は有効な非圧縮SEC1 P-256点65 byte、先頭04。署名はECDSA-P256-SHA256の
IEEE P1363形式r||s、64 byte。device IDはSHA256(device_pub)先頭8 byteをbig-endian u64として読む。
JSONでは正規10進文字列。承認時は短いIDだけでなく公開鍵全体を比較し、ID衝突による別鍵上書きを拒否する。
Rustの公開点検査はringの検査専用ECDH primitiveを使用するが、その結果と一時鍵はwire・鍵導出へ使わない。
公開点の検査はこのprimitiveに依存する。

## QRとresume

```text
https://example.com/app/#v=2&s=<S>&p=<pc_peer_id>&k=<pc_pub>&t=<token>&e=<expiry>
```

s/k/tは32/65/32 byteのパディングなし正規base64url。fragmentはv,s,p,k,t,eの順で各1回。
重複・未知・欠落項目、percent encoding、余分な区切り、v1を拒否する。
peer IDはASCII [A-Za-z0-9_-]{1,128}。期限は先頭ゼロなし10進Unix秒、now < expiry <= now+120。
tokenは乱数32 byteで単回使用。tokenの期限切れはSを失効させない。

base URLはASCII HTTPS、最大2,048 byte。空白・制御文字・非ASCII・query・fragment・userinfo・逆斜線を禁止。
hostは英数字・ドット・ハイフン、各ラベルは空でなくハイフンで開始・終了しない。
任意portは1〜65,535。IPv6 literal、暗黙のURL正規化は扱わない。全URL上限は2,600 byte。
PWAはfragment読み取り直後、非同期処理・保存・ネットワーク開始前に履歴から消す。
SはPSKとroomを別々に載せるより短く、同じ導出を両実装で検証できる。

承認後のresume記録は次の6項目だけを許可し、IndexedDBへ保存する。tokenは保存しない。

```json
{"version":2,"room":"<22 characters>","signalingSecret":"<base64url S>","pcPeerId":"<peer>","pcPublicKey":"<base64url SEC1>","deviceId":"<u64 decimal>"}
```

roomをSから、device IDをローカル署名鍵から再導出して一致確認する。
PC鍵pinをネットワーク入力で置換しない。v1記録は「再ペアリングが必要です」と表示する。
PCは旧承認を復元せず、approved-devices-v2.jsonを使用する。保存失敗は成功扱いしない。

## wireと署名

整数はunsigned big-endian、文字列は厳密なUTF-8。
nowは呼出元の整数Unix秒で0〜9,007,199,254,740,991−3600。時刻後退を拒否する。
制御の先頭はprotobufで不正なfield tagの00、次がtype、次がversion 02。制御はReliable。
mistlibの受信ABIはdeliveryを通知しないため、リンクは受信チャネルを推測しない。

| 制御 | byte列（連結、typeは16進） | サイズ |
|---|---|---:|
| ClientHello | 00 01 02, purpose:u8, device_pub:65, nonce_c:32, label_len:u8, label | 102 + label長 |
| ServerHello | 00 02 02, pc_pub:65, nonce_s:32, sig_pc:64 | 164 |
| ClientFinish pair | 00 03 02, sig_dev:64, pair_mac:32 | 99 |
| ClientFinish resume | 00 03 02, sig_dev:64 | 67 |
| Status | 00 20 02, status:u8, sig_pc:64 | 68 |
| Close | 00 22 02, reason:u8, sig_sender:64 | 68 |
| Rotate | 00 23 02, new_S:32, sig_pc:64 | 99 |

purposeはpair=0/resume=1。labelはUTF-8で0〜32 byte、C0/DELを拒否。
nonceはそれぞれ独立した32 byte乱数。ServerHelloの公開鍵は保存pinと一致必須。
CHはClientHello全体、SH0はServerHello先頭100 byte。
LP(x)=u16be(byte_length(x))||x、roomとpeer IDはASCII。

```text
TH2 = SHA256(utf8("tc-mocap link v2")
             || LP(room) || LP(pc_peer_id) || LP(device_peer_id) || CH || SH0)
sig_pc = ECDSA-P256-SHA256(pc_key, TH2)
TH3 = SHA256(TH2 || sig_pc)
sig_dev = ECDSA-P256-SHA256(device_key, TH3)
pair_mac = HMAC-SHA256(token, TH3)
sas = decimal6(u32be(SHA256(utf8("sas") || TH3)[0..4]) mod 1000000)
```

ECDSA APIはTH2/TH3の32 byteをさらにSHA-256する。
両公開鍵、両nonce、room、両peer ID、purpose、labelを署名へ結合する。
resumeでも新nonceと両署名を使い、PCは同じ公開鍵が承認済み・未失効か確認する。

Status/Close/Rotateはそれぞれ以下のdigestへ署名する。bodyはstatus1/reason1/new_S32 byte。

```text
SHA256(utf8("tc-mocap status v2") || TH3 || body)
SHA256(utf8("tc-mocap close v2")  || TH3 || body)
SHA256(utf8("tc-mocap rotate v2") || TH3 || body)
```

status=accepted0/pending1/rejected2。reason=normal0/protocol1/authentication2/expired3/revoked4/rejected5。
未知値・想定外状態・長さ・余分な末尾は拒否。StatusはPCのみ、Rotateはacceptedで一度だけ受理する。
過去セッションの署名は現在のTH3に使えない。

## 承認・寿命・アプリデータ

全接続が単一PcAuthorityを共有する。MAC検証とtoken消費は原子的で最初の成功のみpendingへ進む。
MAC失敗は招待全体で最大5回、切断でリセットしない。消費後は拒否・切断・期限切れでもtokenを再利用しない。
利用者が両画面のSASと端末を照合してPCで承認するまで双方向の上位配送は禁止。
承認レジストリは最大256端末。保存成功後にacceptedを送り、未成立承認が残る場合はfail closedとする。

承認後は空でなく先頭ゼロ以外のEnvelope bytesを、そのまま最大65,536 byteまで渡す。
追加ヘッダー・カウンタ・AEAD tagは無い。リンクはprotobufを解釈せず上位のdecoder/上限検査へ渡す。
送信はReliable/Unreliableを呼出元が選ぶ。既存のsession/sequence/clock/epoch検査を維持する。
DTLS保護の無い生bytesをこのAPIへ入力してはならない。

ReliableとUnreliable間には順序保証が無い。PCはaccepted送信後、端末から最初のアプリデータを受けるまで
Unreliable送信を禁止する。端末はaccepted後、最初のprotobuf HelloをReliableで送る。
pending→pending、accepted後のStatus、承認前data、再ClientHello、closedからの復帰は禁止。
ハンドシェイク10秒、pending120秒、accepted3,600秒で期限切れ。無通信時もtick(now)、
送信時も期限・失効を検査する。再接続は新しいリンク・nonceを使用する。

## 失効と鍵更新

PCは新S、次に承認削除の順で所有者限定ストアへ保存し、旧招待を閉じる。
途中中断後に承認削除済みの旧Sで再開しないため、Sの保存を先に行う。
残る承認済み・接続済み端末だけに署名付きRotateを旧認証済みDTLSチャネルで送る。
失効端末へ新Sを送らない。旧ノード終了を待ち、新設定で初期化・設定照合・新roomへのjoinを行う。
旧roomのイベント・キューからアプリ配送を再開しない。
端末はRotateの署名を検証し、新resume記録を保存してから再接続する。

未接続・通知取りこぼしの端末は新QRが必要。送信API成功は受信・保存完了を意味しない。
保存・キュー・再初期化失敗は接続停止とし、旧Sへfallbackしない。

## APIと検証

RustはSignalingSecret、Invite、ResumeRecord、PcIdentity、PcAuthority、PcLink、DeviceLinkを提供。
handle/handle_onはSend、Deliver、PairingPending、Accepted、Closed、端末側SignalingSecretRotatedを返す。
sealは名称を維持するが、承認済みbytesの検査とコピーのみ。呼出元は処理と永続化を直列化し、
Deliverだけを上位へ渡す。TypeScriptは同じwireをWebCryptoで実装し、古い非同期完了を破棄する。

合成ベクトルは [pairing-v2.json](test-vectors/pairing-v2.json)。
fixtureは運用鍵ではない。stdio相互運用はpair/SAS/承認、両チャネル双方向、protobuf、
resume、署名付き更新、失効を対象とする。実スマホ・公開リレー・LAN/WAN・パケットキャプチャは未検証。

## 保護の限界

秘密の無いリレーのSDP改ざんはPSK認証で拒否する。一方、現在のS保持者がリレーを制御すると、
長期鍵署名を転送しながら他端末のDTLSを中間者攻撃できる。共有秘密保持者に対する追加レコード暗号は無い。
SASは盗まれたQRによる別端末の登録競争を検出するためで、この共有PSKの限界を解消しない。
PC・端末・静的配信元の侵害、長さ・タイミング秘匿、通信妨害耐性は保証しない。
