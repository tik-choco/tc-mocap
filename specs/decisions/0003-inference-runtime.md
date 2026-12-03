# 0003: PC 推論 runtime とモデル境界

状態: 採用（実 GPU・実モデル経路は未検証）

## 選択と版の固定

Rust ラッパーは workspace 契約の `ort = "=2.0.0-rc.13"` を使う。
`default-features = false`、`load-dynamic` によりビルド時の DLL ダウンロードを
行わない。本 crate で `api-24` を明示し、ONNX Runtime **1.24.2** のリリース
版を採用候補として固定する。rc 系の変更や C API の自動追随を避けるため、
ラッパー・C API・DLL・GPU 依存を別々に確認してから更新する。

参照: [ONNX Runtime 1.24.2 release](https://github.com/microsoft/onnxruntime/releases/tag/v1.24.2)。
この版の選択は実機で互換性を確認したという意味ではない。

DLL は config のパスを優先し、未指定なら `MOCAP_ORT_DYLIB` を使う。
未指定・ロード失敗時はエラー。暗黙の DLL 検索・取得経路は使わない。
同一プロセスでの別 DLL への再初期化は禁止。呼び出し側は他の ort API より先に
この初期化を行う。他で environment が設定済みなら privacy 設定を証明できず失敗する。
telemetry を無効化し、runtime の生ログは転送しない。

safe wrapper は `OrtApiBase.GetVersionString` を公開していないため、Windows の
薄い FFI 境界で指定 DLL の `OrtGetApiBase` を解決し、version string が厳密に
`1.24.2` であることと C API 24 の存在を初期化前に検査する。
これはバイナリ全体のハッシュ検証やリリース署名検証ではない。配布時には
DLL 自体のハッシュ・依存 DLL の版を別途固定する必要がある。
manifest の `required_runtime` は `ONNX Runtime >=1.24.2,<1.25.0` のような
3 成分数値と `=`, `>=`, `<=`, `>`, `<` の比較をサポートする。
DLL preflight は Windows 専用。非 Windows は初期化エラーにする。

## EP の順序と fallback

config の配列順に CUDA、TensorRT FP16（明示 opt-in）、DirectML、CPU を登録する。
既定は CUDA → DirectML → CPU。TensorRT を先頭にして CUDA を補助に置く比較も
config で可能。DirectML が候補に含まれる場合は sequential execution とし
memory pattern を無効化する。

登録成功や `is_available` だけを active EP と見なさない。session 作成後、モデル
形状のゼロ入力で 1 回実行し、kernel profile の `args.provider` を収集する。
EP が不明な場合も失敗する。`forbid_cpu_fallback=true` で CPU のみならエラー。
混在 graph は `CPUExecutionProvider+CUDAExecutionProvider` 等とそのまま報告する。
この設定は CPU ノードを 1 個も許さない strict GPU モードではない。
`ModelInfo.execution_provider` は pose と detector の実際の EP を区別して示す。

プロファイルは合成入力の初回だけを一時ディレクトリで生成し、検査後に削除する。
実画像・関節・動作の記録はしない。EP 確認後は profiling を停止する。
異常終了で一時ファイルが残る可能性はあるが、含まれるのは合成実行の timing・
graph 名・形状であり撮影データではない。

## モデルと追跡

JSON schema と Rust の意味検証を使い、重みを streaming SHA-256 で照合する。
ORT に渡す bytes も再検証し、照合後のファイル差し替えを読み込み時に検出する。
単一ファイルの ONNX が対象。分割 external-data モデルは未対応。
重み・学習データ条件はコードライセンスと別に記録し、未検証の重みを再配布しない。
ローカルに置かれた重みを読むだけで、モデル取得用の通信コードは持たない。

NV12/YUY2/RGB/BGRA → bilinear affine crop → NCHW f32 正規化 → session →
SimCC または heatmap decode → 元画像座標で関節を出す。
低信頼関節は欠測。COCO-WholeBody 0..22 を body+feet に対応づける。
MediaPipe の対応表は PWA が管理する。

ROI は信頼関節 bbox、余白、平滑化で更新する。定期・低信頼・ROI loss・サイズ変更で
再検出する。trait の `roi=None` は毎回検出を要求する。
detector がない場合は呼び出し側の明示 ROI が必要で、定期再検出は外部 ROI に依存する。
1 estimator を 1 camera に割り当て、撮影/ネットワークの実行系から分離する。

人物候補が複数ある場合は自動選択しない。選択後の再検出は ROI の重なりで対応し、
一致しない人物や曖昧な候補に切り替えない。解像度変更時も選択 ROI の正規化位置を
維持して再検出する。明示 `reset_tracking` で再選択する。
外観 ReID は未実装なので、交差・完全遮蔽後の本人識別は保証できない。

## 性能と未検証

最適化の順序: 最新 frame slot と専用推論 worker、コピー削減、
ROI/検出頻度/モデルサイズ/FP16、入力ごとの推論率、最後にコード最適化。
本実装は再利用 host buffer と借用 tensor を用いる CPU 前処理の基準経路。
GPU 前処理・I/O Binding・GPU コピー計測は未実装・未検証。zero-copy は主張しない。
INT8 と TensorRT engine cache は有効化しない。

`ort_bench` は合成フレーム N 回の p50/p95、実 EP、session 初回実行を含む
compile 時間を表示する。hash 照合を含む全 constructor 時間も別に表示する。
数値は実行時にだけ生成する。DLL/モデルがない環境で測定値を作らない。

未検証: 実 GPU、実 ONNX export の形状/前後処理一致、CUDA/DirectML の実ノード割当、
TensorRT FP16 の足部精度・初回 compile・engine cache 互換性、実カメラの
色域/レンジ（現行 Frame に属性がなく BT.601 limited range を仮定）、遅延数値、
VRChat 同時利用時の GPU 予算、runtime/依存 DLL の通信監査。
