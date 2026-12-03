# 受け入れ試験

実機・ネットワーク試験は未実施であり、リリース判定は未完了。

状態「自動化済み」は実在する自動テストがあること、「手動」は手動試験として定義済みのこと、「未実施」は実行証拠がまだないことを表す。手動とした行も実行済みではない。自動化済みでも合成/loopbackの検証範囲に限られ、実機の代替ではない。自動化済みは全テストの実行済みを意味しない。

crateとテスト名を併記する。Rustの再現形は `cargo test -p <crate> --offline --locked <test-name>`。PWAは `apps/mobile-web` で `npm.cmd test -- <test-file>`（既存依存のみ）。ignoredやskipを合格件数に含めず、protocol golden全10組が存在しTS比較でskipなしを確認する。

## 単体

| ID | 目的 | 手順 | 合格基準 | 自動テスト・根拠 | 状態 |
|---|---|---|---|---|---|
| U01 | 歪み・軸・ray | core数値テスト | 投影/ray/歪み往復が既定許容誤差内 | mocap-core: `distort_undistort_roundtrip`, `ray_passes_through_projected_point` | 自動化済み |
| U02 | 外部校正の独立検証 | 合成boardでfit/holdoutを分離 | 不十分な配置と共有検証入力を拒否、720p換算残差中央値2 px/p95 5 pxの設計ゲートを適用 | mocap-calibration: `multiview_fitting_rejects_outlier_frames_and_passes_independent_quality`, `validation_api_rejects_reused_and_relabelled_frames` | 自動化済み |
| U03 | VR整列 | tip offset付き合成点群 | scale/reflectionを導入せず独立点を検証 | mocap-calibration: `vr_alignment_rotates_tip_offsets_rejects_sample_outliers_and_checks_holdout`, `kabsch_does_not_fit_scale_or_return_a_reflection` | 自動化済み |
| U04 | 時計・不確実性 | drift/非対称遅延/時刻種別を注入 | 真値誤差を試験条件内で被覆、arrivalを露光遅延としない | mocap-time-sync: `offset_and_200_ppm_drift_lock`, `asymmetric_delay_uncertainty_covers_true_error`, `timestamp_kinds_add_distinct_terms_and_arrival_is_unknown_latency` | 自動化済み |
| U05 | 融合・接地・回転 | 合成2/4視点を入力 | 真値に対するテスト許容誤差、左右・接地・rotation qualityが正しい | mocap-body-fusion: `noisy_moving_skeleton_two_and_four_cameras`, `contact_anchors_horizontal_motion_and_releases_on_lift`, `foot_yaw_and_collinear_rotation_quality` | 自動化済み |
| U06 | 宛先とログ秘匿 | public/mapped/relay/同意不一致 | 非認可経路/同意を拒否、秘密/SDP非出力 | mocap-privacy-policy: `mapped_ipv4_preserves_every_class`, `authentication_approvals_interfaces_and_path_changes`, `secrets_and_arbitrary_sdp_are_not_logged` | 自動化済み |
| U07 | 数値診断 | stage/histogram/JSONを検査 | 非露光E2E拒否、非有限値拒否、座標/画像/自由文字列なし | mocap-diagnostics: `stages_measure_independent_intervals_and_reject_false_exposure_claims`, `aggregate_json_contains_only_numbers_fixed_enums_and_numeric_ids` | 自動化済み |
| U08 | PWA変換と停止 | 回転/crop/欠測/track終了を模擬 | 画像座標・semantic左右維持、欠測0埋めなし、停止でtrack解放 | `coordinates.test.ts`, `joints.test.ts`, `capture.test.ts`, `time.test.ts` | 自動化済み |

## プロトコル互換

| ID | 目的 | 手順 | 合格基準 | 自動テスト・根拠 | 状態 |
|---|---|---|---|---|---|
| P01 | Rust/TS protobuf | Rust golden→TS decode/encode全10組 | bytes/値一致、2^53超とu64最大をBigInt保持、optional欠如を区別、skipなし | mocap-protocol: `golden_envelopes`; PWA `protocol/golden.test.ts` | 自動化済み |
| P02 | 暗号の独立照合 | 共通pairing-v1.jsonを両実装で計算 | HMAC、確認コード、ID、署名対象bytesが独立計算値と一致 | mocap-local-server: `pairing_v1_vector_matches`; PWA `pairing/vector.test.ts` | 自動化済み |
| P03 | 不正値/版/将来field | 64 KiB境界、未知enum/body、NaN、範囲外を注入 | 規定の拒否、未知追加fieldだけはskip、欠測は不在 | mocap-protocol: `envelope_rejection_paths_and_exact_byte_boundary`, `additive_unknown_fields_are_skipped_and_unknown_body_is_rejected`, `all_pose_numeric_fields_reject_nonfinite_values` | 自動化済み |
| P04 | 認証と失効 | loopback TLS/WSSで署名/期限/失効/形式 | 未認証binary不通過、4401/4400が契約通り、失効即切断 | mocap-local-server: `full_pairing_tls_and_websocket_success_and_revocation`, `websocket_bad_signature_timeout_binary_before_auth_text_and_oversize` | 自動化済み |
| P05 | 実PWAとPC相互接続 | [H03–H04](hardware-test-procedures.md#h04) | CA/確認コード照合、承認前撮影なし、session/epoch再登録、失効拒否 | [pairing-api.md](pairing-api.md)、P04の実端末版 | 未実施 |

## 故障注入

| ID | 目的 | 手順 | 合格基準 | 自動テスト・根拠 | 状態 |
|---|---|---|---|---|---|
| F01 | 観測欠落・GPU停止相当 | 入力停止を模擬、実GPU停止は[H10](hardware-test-procedures.md#h10) | 設計初期値100 ms超でdegraded、300 ms超でlost、無期限正常保持なし | mocap-body-fusion: `dropout_degrades_then_loses_and_prediction_stops` | 自動化済み |
| F02 | 悪校正・非同期・左右/鏡像 | fault生成と融合をそれぞれ実行 | 生成器が故障を再現、融合が対象テストを拒否/補正。全組合せの統合合格とはしない | mocap-synthetic-input: `bad_calibration_changes_advertised_geometry_only`, `nonsynchronization_offsets_reported_time_but_preserves_true_clock`, `reflection_and_joint_swap_produce_distinct_faults`; fusion: `swapped_legs_are_repaired_per_camera` | 自動化済み |
| F03 | epoch/時計reset/順序/flood | 旧epoch、時刻jump、burstを注入 | 旧校正混用なし、有限資源、再同期要求、独立stream維持 | mocap-protocol: `sequence_guard_epoch_reorder_overflow_and_capacity`, `token_bucket_refill_flood_clock_rejection_and_per_stream_isolation`; fusion: `epochs_require_explicit_calibration_rebinding` | 自動化済み |
| F04 | カメラ参加/退出 | 合成追加/削除・bad join | 品質未通過camera不採用、残りの推定継続 | mocap-body-fusion: `camera_join_leave_preserves_estimates_and_rejects_bad_join` | 自動化済み |
| F05 | 人物鏡像/交差後の取り違え | [H07](hardware-test-procedures.md#h07)で既知左右動作、別人を出入りさせる | 曖昧な人物を自動採用せず停止/通知。本人識別保証を表示しない | ROI/association、外観ReID未対応 | 未実施 |
| F06 | 実USB断/phone lock/Wi-Fi断/モデル不正 | [H01](hardware-test-procedures.md#h01)、[H04](hardware-test-procedures.md#h04)、[H10](hardware-test-procedures.md#h10) | エラー提示・track解放/再認証、旧観測不使用、既知配置は回復後1秒以内の設計目標。新規校正は別計上 | PWA `capture.test.ts`, `protocol/client.test.ts` は部分模擬のみ | 未実施 |
| F07 | mistlib誤起動 | backendを明示選択して開始 | Unavailableを示し、別backend/外部経路へ暗黙切替しない | mocap-transport-mistlib: `adapter_reports_every_blocker_and_never_emits_events` | 自動化済み |

## 通信監査

| ID | 目的 | 手順 | 合格基準 | 自動テスト・根拠 | 状態 |
|---|---|---|---|---|---|
| C01 | 公開ソース/生成物の静的検査 | `node scripts/privacy-audit.mjs --verbose`、対象distの存在/生成版も記録 | findingsなし、例外を個別review。静的検査は合格済み、ネットワーク合格にはしない | `scripts/privacy-audit.mjs` | 自動化済み |
| C02 | WAN有効/遮断 | [H12](hardware-test-procedures.md#h12) | WAN有効で外向き試行なし、遮断でも事前配置で動作 | 実ネットワーク監査 | 未実施 |
| C03 | DNS/IPv6/VPN/NIC/再接続 | H12 | 認証済み選択LAN以外の経路なし。mDNS起動時制約の解消を要求 | policy単体のみ、実パケットなし | 未実施 |
| C04 | SDK/ORTと失敗経路 | H12、60秒周期を超える観測 | 統計・CDN・model取得・uploadなし、依存WASM/DLLを含む | PWA `privacy.test.ts` とC01は静的部分のみ | 未実施 |
| C05 | 保存・秘密・CA | [H03](hardware-test-procedures.md#h03)、H12、停止後store/cache/log確認 | 既定録画/音声なし、鍵非配信・ACL適切、招待非ログ、削除手順成功 | server `static_distribution_rejects_private_store_files` は部分確認 | 手動 |

## 実機精度・性能

評価条件: 1人、明るい室内、固定2–4カメラ、全身可視、校正/時計ゲート合格、VRChat同時実行。以下の数値は全て**設計目標**。独立した実寸基準と一度固定した剛体整列を用い、フレームごとの整列・root-relative値・目視で絶対誤差を代替しない。

| ID | 目的 | 手順 | 合格基準（設計目標） | 自動テスト・根拠 | 状態 |
|---|---|---|---|---|---|
| A01 | 腰・両足位置 | [H07](hardware-test-procedures.md#h07) | 各部位の誤差平均40 mm以下、p95 80 mm以下 | 合成fusionテストは実機基準なし | 未実施 |
| A02 | 足回転 | H07、[H06](hardware-test-procedures.md#h06) | 足ローカル軸固定、回転誤差平均10°以下/p95 20°以下 | 同上 | 未実施 |
| A03 | ジッター・滑り | H07、静止/接地10秒区間 | 静止中心距離p95 10 mm以下、接地水平軌跡径20 mm以下。出力凍結による達成は禁止 | 同上 | 未実施 |
| A04 | 撮影→OSC/表示遅延 | [H09](hardware-test-procedures.md#h09) | PC p95 60 ms以下（改善40 ms）、PWA p95 100 ms以下（改善70 ms）。露光不明時は達成判定不可。表示は別報告 | diagnosticsは時刻種別を検証するだけ | 未実施 |
| A05 | 融合・出力周期 | H09で観測投入/推論と分離測定 | 4カメラ1人fusion p95 3 ms以下、出力基準60 Hz/選択90 Hz。観測fpsも別記録 | fusion `timing_four_cameras` はignored合成計測のみ | 未実施 |
| A06 | ORT経路・GPU予算 | [H02](hardware-test-procedures.md#h02)、H09 | 指定DLL/SHA、実EPを報告、CPU-only silent fallback拒否。速度値単独の合格目標なし | `ort_bench`、実DLL未実行 | 未実施 |

## VRChat互換

| ID | 目的 | 手順 | 合格基準 | 自動テスト・根拠 | 状態 |
|---|---|---|---|---|---|
| V01 | 頭/手首OSCQuery | [H05](hardware-test-procedures.md#h05) | 動的portで3 pose受信、実型/軸/時刻/offsetを記録 | loopback bridge testのみ | 未実施 |
| V02 | 3点位置/回転/FBT割当 | [H06](hardware-test-procedures.md#h06) | メートル/度、左右・上下・前後、ZXY複合回転が正しく、IDと部位割当を区別 | `translation_goldens`, `rotation_goldens_and_combined_order` は数値のみ | 未実施 |
| V03 | Lost/再起動/recenter等 | [H10](hardware-test-procedures.md#h10) | 古い宛先/原点を使わず停止・再検証、FBT再校正を案内 | `lost_trackers_are_not_held_and_invalid_poses_rejected` は送信側のみ | 未実施 |
| V04 | VRChat描画負荷 | H09、同一シーンのFBTなし/あり比較 | 基準が目標fpsを満たし、p95 frame time増加10%以内（設計目標） | 実クライアント未実行 | 未実施 |
| V05 | Quest単体 | H05/H06/H12を明示LAN宛先で別実施 | 当該版の正式OSC入出力・割当・認可・通信を確認、PCVR結果から推定しない | scope制約あり | 未実施 |

## 長時間運転

| ID | 目的 | 手順 | 合格基準 | 自動テスト・根拠 | 状態 |
|---|---|---|---|---|---|
| L01 | 安定性・熱・drift | [H08](hardware-test-procedures.md#h08) | 2時間でcrash・単調メモリ増加なし（設計目標）。温度/fps低下/校正driftも記録 | なし | 未実施 |
| L02 | 構成差と再参加 | USB2台、USB+phone、phone2/4台を別run | 各構成を個別評価、未対応/未実施を表示、退出後も他camera継続 | 合成最大32台は実機保証ではない | 手動 |

リリースは通信監査の必須項目に全合格し、最小構成で基本動作と性能を実測し、未対応条件をREADMEに明示してから判定する。mDNSの厳密bindやmistlib未充足ゲートを既知制約と記しただけで要求の合格へ変更しない。
