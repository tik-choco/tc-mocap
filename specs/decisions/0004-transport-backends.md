# ADR 0004: 初期通信は認証済みローカル WSS

状態: 採用。

## 決定

初期の `keypoints_only` 通信は、承認済み撮影端末から処理 PC へ直接接続するローカル WSS backend とする。TLS は install-local CA を使用し、端末鍵による challenge 認証、PC 上の明示承認、失効、再ペアリングを [pairing-api.md](../pairing-api.md) のとおり実施する。自己申告 peer ID、IP、room 名だけでは認証しない。これは backend 選定の決定であり、本 ADR によるサーバー実装・実機動作確認を意味しない。

`TransportAdapter` で backend 境界を維持する。mistlib は選択肢として識別可能にするが、プライバシー要件の不適合・未確認項目が残る間は `MistlibTransport::start` を `Unavailable` にする。失敗理由を表示し、外部経路や別 backend へ暗黙に切り替えない。利用者が local WSS を明示選択した場合にその経路を開始する。

## 根拠とトレードオフ

ローカル WSS は相手 PC、実際のソケット宛先、TLS 信頼、端末鍵認証を一つの直接経路として管理できる。既存ペアリング契約と整合し、STUN/TURN、Nostr、overlay、中継ノードを必要としない。

WSS の基盤は TCP なので、パケット損失時に後続データも待たされる head-of-line blocking がある。有限の観測キューで古い未送信フレームを破棄しても、TCP に渡したバイトの再送や順序保証は取り消せない。したがって `Delivery::Unreliable` はアプリ側で古い観測を捨てる意味として扱い、UDP 相当の配送を保証しない。シーケンス番号と時刻で古い観測・重複を捨て、Reliable 制御が観測 backlog に埋もれないようにする。実際の遅延、p50/p95、輻輳時の観測鮮度、メモリを測定する。現時点で性能優劣の実測値はない。

WebRTC の unordered/再送0 data channel はリアルタイム観測に適している可能性がある。ただし mistlib は直結リンクの設定を提供する一方、中継時に ReliableOrdered へ変わり、保存停止、認可、実経路観測等にも不足がある。これらを満たすまで採用しない。独立した直接 WebRTC backend は対象外とする。

`lan_video` は別の明示 opt-in 機能とし、WSS の Reliable メッセージへ映像を細切れに積む設計は採らない。mistlib native は RTP 受信コードを持つが、画素デコード・GPUへの低コピー入力が完成しているとは扱わない。

## プライバシーと接続失敗

LAN listener は選択した private IP のみ、管理 API は loopback のみ。Host/Origin、サイズ・頻度、鍵失効と認証前データ拒否を適用する。端末は PC 証明書を検証し、PC はデバイス鍵の署名を検証する。CA 導入、指紋確認、一時的な証明書配布の手順は pairing API に従う。

公開 signaling/STUN/TURN、外部 relay、CDN、分析/クラッシュ upload を追加しない。再接続・NIC変更後も実宛先を再検証し、承認済み LAN 直接経路を確立できなければエラーを表示する。音声取得・既定録画を禁止し、ログには payload、座標、招待秘密、SDP全文、私有鍵を出さない。WSS の採用だけで OS やブラウザーの独立通信まで保証するものではない。

## 見直す条件

- mistlib の全採用ゲートを解消し、同一 commit/パッチ集合の native と WASM で再監査が完了する。
- Nostr build 除外、空 ICE 実効設定、ソケット前認可、PC接続固定、中継送受信禁止、保存/複製完全停止、paired key と DTLS identity の結合、selected path と restart 監視が試験で成立する。
- WAN遮断、IPv6/VPN/複数NIC/mDNS、偽peer・盗用room・失効・通信断の試験で外部 fallback と未認証データ配送がない。
- 実際の端末・LANで WSS の head-of-line blocking が要求を阻害し、WebRTC が観測鮮度・遅延を改善する測定結果が得られる。単に平均 throughput が上がるだけでは切り替えない。

切替は明示的な設定変更として行い、両端末の版と能力を確認する。API/wire 安定性が保証されない mistlib の自動更新は行わない。現在の通信・遅延・TLS導入・実機相互接続は未検証。
