# 校正のOpenCV照合（合成データのみ）

対象: `mocap-calibration` の暫定Rust PnP、
`mocap-core::Intrinsics` のBrown-Conrady順変換・逆変換、開発用ChArUco校正。
OpenCV contrib headless 4.12.0.88（`cv2.__version__ = 4.12.0`）、NumPy 2.2.6。
実カメラ・GPU・Quest・スマートフォン・VRChatは使用していない。

## 方法

`tools/calibration/crosscheck_pnp.py`、乱数seed `20261007`、120ケース。
平面ボード60ケース、非平面点群60ケース、各35点。平面点群は
0.6 × 0.4 m、非平面点群は0.6 × 0.4 × 0.4 mの範囲。
画像1280 × 720、`fx=900, fy=905, cx=640, cy=360`。
距離0.8 / 1.5 / 3 / 5 mを両形状で試し、Rodrigues回転ベクトルの
各成分を[-0.9, 0.9] rad、平行移動Xを±0.25 m、Yを±0.15 mで変化させた。
歪み係数は次の3組（`k1,k2,p1,p2,k3`）:

```text
(0, 0, 0, 0, 0)
(-0.15, 0.035, 0.001, -0.0007, -0.004)
(0.12, -0.025, -0.002, 0.001, 0.003)
```

OpenCV `projectPoints`で画像点を作り、各座標に独立Gaussian雑音
σ=0 / 0.2 / 0.8 pxを加えた。OpenCV `solvePnP` のITERATIVEとSQPNP、
Rust `solve_pnp`を、既知intrinsicsと同じ歪み付き画像点で実行。
Rust側はstdin JSONの例 `pnp_json`から呼ぶ。回転差は相対回転行列の
skew成分とtraceから`atan2(sinθ,cosθ)`で求め、微小差を丸めない。
並進差はメートル単位のL2距離。再投影統計は各点の2D残差長、中央値と
線形補間p95。各Rust呼出しは `cargo run -q --offline`、専用targetを使用。

共線点、同一点の重複、3点のみ、非平面4点、全画像点のcollapseも別途試した。
ビルド・実行環境の失敗を入力拒否として数えず、実験を中断する。
この試験はRANSAC外れ値耐性、実撮影の人物・ボード検出誤りの評価ではない。

## PnP結果と判定

LM停止条件修正後、Rust成功 **120/120**、`NumericalFailure` **0/120**。
OpenCV ITERATIVE/SQPNPは120/120で姿勢を返した。
以下の差は120ケース全体の最大値（合成データのみ）。

| 比較先 | 回転差 rad | 並進差 m | 再投影中央値差 px |
|---|---:|---:|---:|
| ITERATIVE | 4.96184e-8 | 3.13458e-8 | 1.17075e-6 |
| SQPNP | 0.00430026 | 0.00845619 | 0.0726283 |

修正前は113/120成功で、下記7件が失敗していた。番号は0始まり。
seedとcase番号で再現でき、7件の画像点・3D点・ITERATIVE参照姿勢を
`crates/calibration/src/pnp/regression_cases.json`に合成回帰入力として固定した。

| case | 形状 | 距離 m | 雑音σ px | 修正前 → 修正後 |
|---|---|---:|---:|---|
| 8 | 平面 | 0.8 | 0.8 | NumericalFailure → 成功 |
| 14 | 平面 | 5.0 | 0.2 | NumericalFailure → 成功 |
| 68 | 平面 | 3.0 | 0.2 | NumericalFailure → 成功 |
| 69 | 非平面 | 3.0 | 0.8 | NumericalFailure → 成功 |
| 75 | 非平面 | 1.5 | 0.2 | NumericalFailure → 成功 |
| 93 | 非平面 | 3.0 | 0.2 | NumericalFailure → 成功 |
| 114 | 平面 | 1.5 | 0.8 | NumericalFailure → 成功 |

原因は初期化ではなくLMの停止条件だった。7件とも最適解付近まで収束した後、
丸め誤差で厳密な目的関数減少を観測できず、更新拒否と減衰係数増加を繰り返して
上限で失敗していた。診断時、最初の最適解付近での拒否時の減衰なしGauss–Newton
補正ノルムは約2.3e-13〜4.2e-9だった。診断出力は最終コードから除去した。

修正では、更新の受理とは独立に減衰なしの補正を求める。回転補正と姿勢の並進量に
対する相対補正がsqrt(machine epsilon)以下で、線形化による予測改善量も
画素減算・残差二乗和の丸め精度見積り以下の場合に収束とする。
減衰によって小さくなった試行ステップだけでは収束としない。
絶対勾配・受理時のみの絶対改善量／ステップ判定をこの判定に置き換えた。
予測改善量も確認することで、無雑音入力の解像可能な微小補正を継続する。
Homography/DLT初期化、逆歪み、退化閾値、正深度選択は変更していない。
ランダム再開始は追加していない。

Rustの追加unit testは、上記7件の参照姿勢・残差二乗和・正深度、
最適解からの再refine、無雑音の微小補正、退化・未対応5種類の拒否を検査する。
PythonやOpenCVをunit test実行時の依存にしない。

退化・未対応5ケースはRustが全て拒否。OpenCVは共線点でITERATIVEが
姿勢を返し、3点・非平面4点でSQPNPが姿勢を返した。
「参照実装が値を返す」ことだけを退化の否定や参加許可に使ってはいけない。
非平面4点はRust DLTの明示的な未対応範囲であり、数学的退化とは区別する。

**結論: この120ケースの合成照合ゲートは通過。実機・全入力範囲の信頼性の証明ではない。**
`rust_trust_gate_passed=true`、120ケースの`--strict`実行は終了0。
再投影中央値差は最大約1.2e-6 pxであり、完全一致とは表現しない。
RANSAC外れ値耐性・実撮影の人物やボード検出はこの結果の対象外。

## core歪みの照合

各係数組で500点、合計1500点。正規化座標の各成分を[-0.55, 0.55]から
生成。`intrinsics_json`で実際のcore関数を呼び、同じ点のOpenCV投影／逆変換と比較。

| 係数組 | 順変換最大差 px | OpenCV既定逆変換との差（正規化） | OpenCV収束逆変換との差（正規化） |
|---|---:|---:|---:|
| 歪みなし | 0 | 1.11022e-16 | 1.11022e-16 |
| 負のk1 | 0 | 4.20086e-6 | 2.48253e-16 |
| 正のk1 | 0 | 8.36161e-7 | 2.48253e-16 |

OpenCV既定 `undistortPoints` と、50回・epsilon=1e-14の
`undistortPointsIter`を分けて記録した。coreの20回固定点逆変換は、
この範囲では収束参照と一致した。強い歪み・広角・非可逆係数での保証ではない。

## ChArUco画像からプロファイルまでの試験

`render_synthetic.py`、乱数seed `1947`、各実験76画像。
72枚の移動ボード（fit 54枚、validation 18枚）と、固定した世界基準ボード
4枚（fit 3枚、holdout 1枚）。内部姿勢はOpenCVボードの既知寸法、
既知intrinsics・姿勢から生成。`generateImage`でボードを作り、
2倍解像度で`warpPerspective`、歪みありでは逆写像`remap`、area縮小、
ぼかし、独立読出し雑音を適用した。生成画像は一時ディレクトリに置き、
試験終了後に自動削除。実撮影や録画はしていない。

ChArUcoDetector検出後、fitのみで5係数内部校正。検証用の移動ビューは
intrinsicsを固定して各ボード姿勢のみ推定。固定world holdoutには、
fitしたworld変換をそのまま適用する。worldの誤差は単独にもゲートを適用。
固定world fitの反復性と、fitの時間3分割で内部校正を再実行した場合の
world中心・回転の差を調べる。画像gridのcore逆歪み照合も実行。
最後にRust `CalibrationProfile::from_json` → `to_json` → `from_json`
でチェックし、Python側とも同じ値で往復することを確認してから出力した。

| 指標 | 歪みなし | 歪みあり |
|---|---:|---:|
| 検証残差中央値 px | 0.0906490 | 0.0854315 |
| 検証残差p95 px | 0.297633 | 0.307827 |
| 検証残差最大 px | 1.06113 | 0.773654 |
| 焦点距離の真値に対する最大相対誤差 | 0.00126596 | 0.000976754 |
| 主点の真値とのL2差 px | 3.40876 | 3.22375 |
| world回転の真値との差 rad | 0.00376841 | 0.00251948 |
| worldカメラ中心の真値との差 m | 0.00305634 | 0.00323563 |
| 画像場での真値投影との差の最大 px | 4.61916 | 4.25577 |
| fit / validationの4×3 grid占有率 | 1.0 / 0.916667 | 1.0 / 0.916667 |
| ボード法線角度の広がり degree | 96.5883 | 96.5810 |
| 推定ボード奥行きの広がり m | 0.773025 | 0.772276 |
| 品質ゲート／Rust往復チェック | 通過 | 通過 |

歪みありの真値係数: `(-0.08,0.015,0.0006,-0.0004,-0.002)`。
真値投影比較は正規化X∈[-0.55,0.55]、Y∈[-0.3,0.3]の21×15 grid。
ラスタ化・角点推定の影響があり、検証残差が小さくても主点と画像場投影に
数pxの差が残った。初期の真値比較3px条件はこれを検出して失敗した。
最終の画像合成試験では、焦点距離1.5%、主点／画像場投影5px、
回転0.015rad、中心0.015mを独立の回帰試験許容値とした。
この許容値は検証用中央値2px／p95 5pxゲートを変更しない。
真値との一致を厳密と表現しない。

world = `diag(1,-1,-1) * board` = `(board_x,-board_y,-board_z)`。
原点はOpenCVボード左上の外側角、メートル単位、右手系+Y上。
保存変換は `camera = R_board * diag(1,-1,-1) * world + t_board`。
VR追跡座標への整列と床設定は別工程である。

拒否試験ではworld holdoutだけを30px水平移動させ、検証中央値失敗、
`report.passed=false`、**profileファイルなし**を確認した。
Pythonの5試験は、座標変換とRust PnP、重複画像／directory外パス拒否、
serde往復と品質改ざん／非正規化quaternion拒否、不正JSON／退化PnP拒否、
world holdout故障注入をカバーする。印刷PNG/SVG生成も成功し、SVGを矩形から
再ラスタ化した結果はPNGと画素一致、余白付き検出で24角点を確認した。
実際の印刷縮尺・紙面平坦性は未検証。印刷後の実寸計測を必須とする。

## 再現コマンドと実行結果

リポジトリrootから実行。全Rustビルドはoffline。

```powershell
cargo --offline fmt -p mocap-calibration
cargo build --offline -p mocap-calibration --examples
cargo clippy -p mocap-calibration --all-targets --offline -- -D warnings
cargo test -p mocap-calibration --offline
tools/calibration/.venv/Scripts/python tools/calibration/crosscheck_pnp.py --summary target/calibration-tools/crosscheck.json
tools/calibration/.venv/Scripts/python tools/calibration/render_synthetic.py --summary target/calibration-tools/charuco-undistorted.json
tools/calibration/.venv/Scripts/python tools/calibration/render_synthetic.py --distortion --summary target/calibration-tools/charuco-distorted.json
tools/calibration/.venv/Scripts/python tools/calibration/test_tools.py
tools/calibration/.venv/Scripts/python tools/calibration/print_board.py --output tools/calibration/.venv/print-test.png
tools/calibration/.venv/Scripts/python tools/calibration/print_board.py --output tools/calibration/.venv/print-test.svg
```

全上記コマンド終了0。Rustテスト: unit 1件 + integration 19件成功。
Python: 5件成功。fmt、clippy warnings=0、3 Rust examples build成功。
修正前の追加 `crosscheck_pnp.py --cases 12 --strict --summary target/calibration-tools/strict-check.json`
はRust数値失敗1件を検出して終了1（当時の期待どおり）。
JSON集計・生成画像はgitignored出力にのみ保存し、画像／バイナリを追加していない。

### PnP停止条件修正後の再実行

ChArUco・印刷試験とは別に、同じseed、入力生成、比較、ゲート条件でPnPを検証した。

```powershell
cargo --offline fmt -p mocap-calibration
cargo clippy -p mocap-calibration --all-targets --offline -- -D warnings
cargo test -p mocap-calibration --offline
tools/calibration/.venv/Scripts/python tools/calibration/crosscheck_pnp.py --cases 120 --strict --summary target/calibration-tools/crosscheck.json
```

全コマンド終了0。fmt成功、clippy warnings=0、Rust unit 5件（追加4件）+
integration 19件成功。クロスチェックは120/120成功、退化・未対応5件すべて拒否、
core歪み1500点の照合も通過。詳細JSONはgitignoredの専用targetに保存した。

## 制約・未検証

全結果は合成のみ。実レンズ、fisheye、rolling shutter、露光、圧縮、
照明、ボードたわみ、実焦点設定、印刷スケール、実カメラの固定性、
実機速度、VR整列、人体のcm精度は未検証/unverified。
ChArUcoプロファイル生成は開発ツールであり、Pythonを配布runtime必須にしない。
画像は利用者の明示撮影・入力のみ。カメラ取得・音声・外部送信・既定録画を追加しない。
強い歪みの逆写像やサンプル外の可逆性は保証せず、radial単調性も有限点の検査。
設定／時刻／world静止の正しさは入力者に依存する。再投影一致だけで
人体精度・カメラの物理固定・世界座標とVR座標の一致を証明しない。
KabschのOpenCV等による独立照合はこのツール群では未実施。

上記7ケースの数値停止条件の修正と照合ゲート再試験は完了。
有限差分Jacobianと正規方程式を使う暫定Rust実装であり、極端な数値条件や
強い歪みの収束を保証しない。実機の所要時間は測定していない。

方式の参照:
[OpenCV校正・PnP](https://docs.opencv.org/4.12.0/d9/d0c/group__calib3d.html)、
[ChArUco検出](https://docs.opencv.org/4.12.0/df/d4a/tutorial_charuco_detection.html)。
実装の使い方・プライバシー・axis mapping詳細は
[`tools/calibration/README.md`](../../tools/calibration/README.md)を参照。
