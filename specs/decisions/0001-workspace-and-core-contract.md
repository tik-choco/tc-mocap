# 0001: workspace構成と共通契約crate

- 状態: 採用
- 日付: 2026-10-07

## 決定

- モジュールをCargo workspaceとして構成する。パッケージ名は `mocap-<dir名>`、配布バイナリ名は `tc-mocap`。
- 共通機能を3つのcrateに分ける。
  - `crates/core`（`mocap-core`）: 時刻・ID・関節・カメラモデル・姿勢・`VrPoseSource`/`TrackerSink` trait。他crate同士の依存を減らすため、共通型をここに固定する。
  - `crates/camera-registry`: カメラ状態機械と寄与重み。
  - `crates/local-server`: ローカルHTTPS・ペアリング・端末WSS。
- trait境界: `CameraSource`（capture）、`PoseEstimator2D`（inference）、`TransportAdapter`（transport）、`VrPoseSource`/`TrackerSink`（core）。
- Rustツールチェーンは `rust-toolchain.toml` で固定し、依存は `Cargo.lock` で固定する。外部依存は root の `[workspace.dependencies]` に集約する。

## 理由

実装間の結合を減らし、ローカルUSB・PWAなどの入力を同じ観測モデル（`Pose2DObservation`）へ変換するため。

## 代替案

- trait を各実装crateに置く: 依存方向が複雑になり、合成入力やテストが実装crateに依存するため不採用。

## 性能・プライバシーへの影響

なし（型定義のみ）。`CameraDescriptor.name` などのローカル表示用文字列はネットワーク向けの型に含めない。
