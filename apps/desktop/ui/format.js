/** Format optional finite numbers without turning missing readings into zero. */
export function number(value, unit = "", digits = 1) {
  return typeof value === "number" && Number.isFinite(value)
    ? `${value.toFixed(digits)}${unit ? ` ${unit}` : ""}` : "—";
}

/** Preserve server text and decimal string identifiers verbatim. */
export function text(value) {
  return value === null || value === undefined || value === "" ? "—" : String(value);
}

/** Render three-valued flags without assuming absent fields are false. */
export function flag(value) {
  return value === true ? "はい" : value === false ? "いいえ" : "—";
}

/** Missing accuracy fields remain unknown during upgrades. */
export function accuracyLabel(value) {
  const levels = { none: "未追跡", low: "低", medium: "中", high: "高" };
  const level = Object.hasOwn(levels, value?.level) ? levels[value.level] : "—";
  const cameras = Number.isSafeInteger(value?.cameras) && value.cameras >= 0 ? value.cameras : "—";
  return `精度: ${level}（カメラ${cameras}台）`;
}
export function accuracyRegions(value) {
  const states = { measured: "計測", inferred: "補間", held: "保持", lost: "未追跡" };
  return Object.entries({ head:"頭", torso:"胴体", left_arm:"左腕", right_arm:"右腕", left_leg:"左脚", right_leg:"右脚" })
    .map(([key, title]) => {
      const source = Object.hasOwn(states, value?.regions?.[key]) ? value.regions[key] : "unknown";
      return { key, source, text: `${title}: ${states[source] ?? "不明"}` };
    });
}
export function vmcStatus(value) {
  if (value?.sending === true) return "送信中";
  const reasons = { disabled:"OFF", no_calibration:"校正待ち", no_pose:"姿勢待ち", target_denied:"宛先の承認が必要", emergency_stop:"緊急停止中", send_failed:"送信失敗" };
  return Object.hasOwn(reasons, value?.disabled_reason) ? reasons[value.disabled_reason] : "停止中";
}

const steamVrReasons = {
  disabled: "停止中",
  emergency_stop: "緊急停止中",
  steamvr_not_found: "SteamVR未検出",
  not_installed: "未登録",
  not_registered: "未登録",
  restart_required: "SteamVRの再起動が必要",
  driver_not_connected: "ドライバー接続待ち",
  vr_not_available: "VR機器の入力待ち",
  recalibration_required: "VRで再校正が必要",
  floor_required: "床の確認が必要",
  vr_space_confirmation_required: "VR空間の確認待ち",
  alignment_required: "VR整列が必要",
  space_mismatch: "空間不一致",
  observations_unavailable: "カメラの観測待ち",
};

/** Show setup even with the mode off, and prefer the server gate with the mode on. */
export function steamVrStatus(value) {
  if (!value) return "—";
  if (value.sending === true) return "送信中";
  if (value.enabled === true && Object.hasOwn(steamVrReasons, value.disabled_reason)) {
    return steamVrReasons[value.disabled_reason];
  }
  if (value.steamvr_found === false) return steamVrReasons.steamvr_not_found;
  if (value.installed === false || value.registered === false) return steamVrReasons.not_registered;
  if (value.restart_required === true) return steamVrReasons.restart_required;
  if (value.enabled === true && value.driver_connected === false) return steamVrReasons.driver_not_connected;
  return steamVrReasons.disabled;
}

const steamVrErrors = {
  dll_missing: "アプリと同じ場所にドライバーDLLが必要です",
  steamvr_running: "SteamVRを終了してから実行してください",
  vrpathreg_failed: "ドライバーの登録操作に失敗しました",
  io_error: "ドライバーファイルを操作できません",
  bind_failed: "SteamVRとの通信用ポートを開けません",
};

/** Translate a driver error for the card and for failed admin actions. */
export function steamVrError(code) {
  if (code == null) return "";
  return Object.hasOwn(steamVrErrors, code) ? steamVrErrors[code] : "SteamVRの操作に失敗しました";
}

const labels = {
  Hip: "腰", LeftFoot: "左足", RightFoot: "右足", Chest: "胸", LeftKnee: "左膝",
  RightKnee: "右膝", LeftElbow: "左肘", RightElbow: "右肘",
  Good: "良好", Degraded: "低下", Lost: "未追跡", Active: "使用中",
  Suspended: "一時除外", Disconnected: "切断", Calibrating: "校正中",
  Discovered: "検出済み", Pairing: "ペアリング中", Authorized: "承認済み", WarmingUp: "準備中",
  TimeSyncing: "時刻同期中", Validating: "検証中", Recalibrating: "再校正中", Rejected: "拒否",
  Discovery: "検出", PairingStarted: "ペアリング開始", WarmupStarted: "準備開始", FramesFlowing: "フレーム受信",
  ClockLocked: "時計同期確立", CalibrationReady: "校正準備完了", ValidationPassed: "検証合格",
  ValidationFailed: "検証失敗", QualityDropped: "品質低下", QualityRecovered: "品質回復",
  GeometryChanged: "撮影条件変更", Reconnected: "再接続", UserSuspend: "利用者による一時除外", Revoke: "失効",
  Unsynced: "未同期", Converging: "同期収束中", Locked: "同期確立", Unreliable: "信頼性不足",
  none: "未設定", collecting: "収集中", valid: "有効", invalid: "無効", stale: "再校正が必要",
  usb: "PC直結USB", pwa: "端末PWA", keypoints_only: "関節のみ", lan_video: "承認済みPCへLAN映像",
  focus_unlocked: "フォーカス固定不可", exposure_unlocked: "露出固定不可", white_balance_unlocked: "ホワイトバランス固定不可",
  starting: "起動中", connecting: "接続中", connected: "接続済み", failed: "失敗",
  ready: "準備完了", runtime_missing: "推論ランタイムがありません", model_missing: "推論モデルがありません", error: "エラー",
  downloading: "ダウンロード中", download_failed: "ダウンロードに失敗",
  intrinsics: "内部校正", world: "床の観測", fitting: "計算中", done: "完了",
  Ok: "正常", Stable: "安定", SporadicOutlier: "一時的な外れ値", Suspect: "要確認", RecalibrationRequired: "再校正が必要",
};

const hints = {
  CollectMore: "頭と両手を動かし、観測を追加してください",
  MoveToUncoveredArea: "緑でないマスの方向へボードを動かしてください",
  TiltMore: "ボードをいろいろな方向に傾けてください",
  MoveCloser: "ボードをカメラに近づけてください",
  MoveFarther: "ボードをカメラから遠ざけてください",
  HoldStill: "ボードを動かさずに待ってください",
  NoBoard: "ボード全体をカメラに見せてください",
  PlaceOnFloor: "ボードを表向きに床へ置いてください",
  Ready: "観測がそろいました。次へ進めます",
  MoveArmsWider: "両腕を広く動かしてください",
  TurnAround: "安全を確保して、体の向きを変えてください",
  RaiseHands: "両手を上げてください",
  StepSideways: "安全を確保して、横へ一歩動いてください",
  NeedVr: "VRChatのOSC送信と頭・両手首の入力を確認してください",
  KeepEarsVisible: "両耳が見えるよう顔の向きを調整してください",
  MoveHandsToImageEdges: "両手を画面の端まで動かしてください",
  StepCloser: "周囲の安全を確保して、カメラに一歩近づいてください",
  StepFarther: "周囲の安全を確保して、カメラから一歩離れてください",
  RotateWrists: "手首をいろいろな方向にひねってください",
  RaiseAndLowerHands: "両手を上げたり下げたりしてください",
  TurnHead: "両耳が見える範囲で、頭の向きをゆっくり変えてください",
};

/** Translate collection hints, preserving unknown diagnostics as text. */
export function hint(value, steamVr = false) {
  if (value === "NeedVr" && steamVr) return vrCalibrationError(value, steamVr);
  return Object.hasOwn(hints, value) ? hints[value] : text(value);
}

/** Return remaining whole seconds; absent deadlines stay unavailable. */
export function countdown(expiresAt, now = Date.now()) {
  return typeof expiresAt === "number" && Number.isFinite(expiresAt)
    ? Math.max(0, Math.ceil((expiresAt - now) / 1000)) : null;
}

/** Compute conservative completion badges from the current status. */
export function stepCompletion(status) {
  const cameras = Array.isArray(status?.cameras) ? status.cameras : [];
  const available = cameras.filter(c => !["Disconnected", "Rejected", "Suspended"].includes(c.state));
  const body = bodyCalibrated(status);
  return {
    welcome: status?.link?.signaling === "connected" && status?.setup?.usb_inference === "ready",
    cameras: available.length > 0,
    board: Boolean(status?.setup?.board),
    calibration: available.length > 0 && available.every(c => c.calibration?.state === "valid"),
    alignment: status?.alignment?.state === "valid",
    "vr-calibration": body || available.length > 0 && available.every(c => c.calibration?.state === "valid")
      && status?.alignment?.state === "valid" && (!status?.vr_space || status.vr_space.state === "confirmed")
      && (!status?.floor || status.floor.state === "ready")
      && (!status?.vr_calibration || !["collecting", "solving", "review", "failed"].includes(status.vr_calibration.phase)),
    tracking: body || status?.output_enabled === true && (status?.steamvr?.enabled === true ? status.steamvr.sending === true : status?.osc?.sending === true)
      && cameras.some(c => c.state === "Active") && status?.alignment?.state === "valid"
      && (!status?.vr_space || status.vr_space.state === "confirmed") && (!status?.floor || status.floor.state === "ready")
      && (!status?.vr_calibration || !["collecting", "solving", "review", "failed"].includes(status.vr_calibration.phase)),
  };
}

const array = value => Array.isArray(value) ? value : [];
const availableCameras = status => array(status?.cameras).filter(c => !["Disconnected", "Rejected", "Suspended"].includes(c.state));

/** Choose one actionable instruction; null status represents an unreachable server. */
export function nextAction(status, pairing) {
  const action = (step, message, caption) => ({ step, message, caption });
  if (!status) return action("cameras", "PCのアプリに接続できません。起動を確認してください。", "接続を確認");
  const cameras = availableCameras(status), usb = status.setup?.usb_inference;
  if (status.output_enabled === false) return action("tracking", "停止中。出力を有効にしてください。", "停止を解除");
  if (cameras.length === 1 && status.vmc?.sending === true && status.output_enabled !== false)
    return action("cameras", "2台目のカメラを追加すると精度が上がります。", "カメラを追加");
  if (status.vmc?.sending === true) return action("tracking", "VMCで送信中。", "出力を確認");
  const steamVr = status.steamvr?.enabled === true;
  if (!steamVr && bodyCalibrated(status) && status.osc?.sending !== true) return action("preview", "VRMで確認できます。VRChatへの送信にはVR整列が必要です。", "3Dプレビュー / VRMで確認");
  if (["collecting","solving","done","failed"].includes(status.body_calibration?.phase)) return action("vr-calibration", bodyCalibrationInstruction(status.body_calibration), "VRなし校正を確認");
  const phoneConnected = array(status.cameras).some(c => c.source === "pwa" && !["Disconnected", "Rejected"].includes(c.state));
  if (!bodyCalibrated(status) && !phoneConnected && ["downloading", "download_failed", "runtime_missing", "model_missing", "error"].includes(usb))
    return action("cameras", usb === "downloading" ? "USBカメラの準備を取得中です。" : "USBカメラの準備が必要です。", "準備を確認");
  if (!cameras.length) return action("cameras", "USBカメラかスマホを追加してください。", "カメラを追加");
  if (array(pairing?.pending).length) return action("cameras", "スマホとPCの6桁の数字を確認して承認してください。", "数字を確認");
  if (steamVr && ["steamvr_not_found", "not_installed", "not_registered", "restart_required", "driver_not_connected"].includes(status.steamvr.disabled_reason))
    return action("tracking", steamVrStatus(status.steamvr), "SteamVRを確認");
  if (!stepCompletion(status)["vr-calibration"]) return action("vr-calibration", vrCalibrationInstruction(status), restoredVrProfile(status) && status.vr_space?.state !== "recalibration_required" ? "確認状態を見る" : "校正方法を選ぶ");
  if (steamVr) return action("tracking", steamVrStatus(status.steamvr), "SteamVRを確認");
  if (!stepCompletion(status).tracking) return action("tracking", oscStatus(status), "出力を確認");
  if (cameras.length === 1) return action("cameras", "2台目のカメラを追加すると精度が上がります。", "カメラを追加");
  if (status.placement?.state !== "unavailable" && array(status.placement?.hints).length)
    return action("tracking", "見えにくい部位があります。配置を確認してください。", "配置を確認");
  return action("tracking", "トラッキング中です。VRChat側で Calibrate FBT を実施してください。", "追跡状態を見る");
}

/** Explain conservative completion without treating unknown state as success. */
export function stepDetails(status, pairing) {
  const done = stepCompletion(status), cameras = availableCameras(status);
  const uncalibrated = cameras.filter(c => c.calibration?.state !== "valid").map(c => text(c.label));
  const reasons = {
    welcome: !status ? "PCのアプリとの接続を確認してください" : `スマホ接続: ${label(status.link?.signaling)} / USB準備: ${label(status.setup?.usb_inference)}`,
    cameras: array(pairing?.pending).length ? "スマホの数字を確認して承認してください" : cameras.length ? `利用可能なカメラ: ${cameras.length}台` : "USBカメラかスマホを追加してください",
    board: done.board ? "ボード定義を保存済み。印刷後は定規で実寸を確認してください" : "ボードの寸法を保存してください",
    calibration: uncalibrated.length ? `校正が必要なカメラ: ${uncalibrated.join("、")}` : done.calibration ? "利用可能なカメラはすべて校正済みです" : "先にカメラを追加してください",
    alignment: done.alignment ? "VR座標との整列は有効です" : status?.alignment?.state === "collecting" ? "画面の案内に沿って観測を集めてください" : "カメラとVRの座標を合わせてください",
    "vr-calibration": bodyCalibrated(status) ? "身体基準で校正済みです。3Dプレビュー / VRMで確認できます" : done["vr-calibration"] ? "校正は有効です。VR空間を変更したら再校正してください" : !cameras.length ? "先にカメラを追加してください" : vrCalibrationInstruction(status),
    tracking: status?.steamvr?.enabled === true ? steamVrStatus(status.steamvr) : bodyCalibrated(status) ? "3Dプレビュー / VRMで確認できます。VRChatへはVR整列が必要です" : done.tracking ? "送信中。VRChat側の Calibrate FBT は別途必要です" : oscStatus(status),
  };
  return Object.fromEntries(Object.keys(done).map(step => {
    const pending = step === "cameras" && array(pairing?.pending).length > 0;
    const untouched = !status || (step === "board" && !done.board)
      || (step === "cameras" && !cameras.length && !pending)
      || (step === "calibration" && !cameras.length)
      || (step === "vr-calibration" && !cameras.length)
      || (step === "alignment" && (!status.alignment || status.alignment.state === "none"));
    const badge = done[step] && !pending ? "完了" : untouched ? "未着手" : "要対応";
    return [step, { badge, reason: reasons[step] }];
  }));
}

/** Format the confirmed API capture mode without serializing its object. */
export function usbMode(mode) {
  if (!mode) return "未確認";
  const numeric = value => typeof value === "number" && Number.isFinite(value) ? String(value) : "—";
  return `${numeric(mode.width)} × ${numeric(mode.height)} / ${numeric(mode.fps)} fps / ${text(mode.format)}`;
}

/** Treat unreported paths as unknown rather than claiming a direct connection. */
export function pathLabel(path) { return path === "direct" ? "LAN直接" : "経路不明"; }

const vrFailures = {
  NeedVr: "頭・両手首のVR入力がありません。VRChatのOSCを確認してください。",
  Samples: "頭・両手の観測不足。両耳と手首を映して収集し直してください。",
  Duration: "観測時間が不足。もう少し長く収集してください。",
  ImageCoverage: "画面内の動きが狭すぎます。両手を画面の端まで動かしてください。",
  PlanarMotion: "動きが同じ平面に偏っています。上下・左右・前後に動いてください。",
  DepthSpread: "奥行きの動きが不足。安全を確保し、近づいたり離れたりしてください。",
  HeadRotation: "頭の向きの変化が不足。両耳が見える範囲で向きを変えてください。",
  LeftWristRotation: "左手首の向きの変化が不足。左手首をひねってください。",
  RightWristRotation: "右手首の向きの変化が不足。右手首をひねってください。",
  TimeUnobservable: "映像とVR入力の時刻差を特定できません。速さや方向を変えてください。",
  TimeAtBoundary: "映像とVR入力の時刻差が大きすぎます。接続と処理遅延を確認してください。",
  Initialization: "カメラ位置を推定できません。見える範囲と動きを増やして収集し直してください。",
  OptimizerNotConverged: "計算が収束しません。カメラを固定して収集し直してください。",
  Conditioning: "動きの種類が不足。上下・左右・前後と向きを変えてください。",
  FocalUncertainty: "レンズの推定が不安定です。動く範囲を増やすかボード内部校正を使ってください。",
  PrincipalUncertainty: "画像中心の推定が不安定です。画面の広い範囲で手を動かしてください。",
  OffsetMagnitude: "頭・手首とVR機器の対応が不安定です。装着と検出を確認してください。",
  TrainingResidual: "映像とVR入力の対応が合いません。両耳・手首の見え方を確認してください。",
  HoldoutResidual: "別の観測で校正を確認できません。カメラを固定して収集し直してください。",
  TooManyOutliers: "検出の乱れが多すぎます。遮る物や明るさを確認してください。",
  CrossCameraSamples: "同時観測が不足。複数カメラに両耳と両手を映してください。",
  CrossCamera3d: "カメラ間で位置が合いません。固定位置と見え方を確認して収集し直してください。",
  LeaveOneCameraOut: "別カメラで校正を確認できません。角度と見える範囲を調整してください。",
  InvalidGeometry: "レンズやカメラ位置の推定が不適切です。収集し直すかボード校正を使ってください。",
  capacity: "収集上限に達しました。キャンセルしてから収集を開始し直してください。",
  Capacity: "収集上限に達しました。キャンセルしてから収集を開始し直してください。",
  no_cameras: "先にカメラを追加して撮影を開始してください。",
  invalid_sample: "観測を利用できません。カメラを固定して収集を開始し直してください。",
  collection_changed: "撮影条件が変わりました。カメラを固定して収集を開始し直してください。",
  solve_failed: "校正を計算できませんでした。案内に沿って収集を開始し直してください。",
  worker_failed: "計算処理が終了しました。校正を開始し直してください。",
  collection_queue_capacity: "観測の受け取りが追いつかず収集上限。キャンセル後に開始し直してください。",
  collection_capacity: "収集上限に達しました。キャンセル後に開始し直してください。",
  collection_timeout: "収集時間の上限に達しました。キャンセル後、両耳と両手を映して開始し直してください。",
  capture_time_changed: "撮影時刻の基準が変わりました。接続を確認して開始し直してください。",
  invalid_detection: "関節を観測できません。両耳と両手首を確認して開始し直してください。",
  camera_or_timestamp_changed: "カメラか時刻の基準が変わりました。接続と撮影条件を確認して開始し直してください。",
  camera_changed: "カメラの構成か撮影条件が変わりました。固定して開始し直してください。",
  detection_model_changed: "関節検出モデルが変わりました。収集を開始し直してください。",
  solver_failed: "校正を計算できません。カメラを固定して開始し直してください。",
};

/** Translate safe error codes without displaying sensitive solver structures. */
export function vrCalibrationError(value, steamVr = false) {
  if (value === "NeedVr" && steamVr) return "SteamVRでHMDと両コントローラーの追跡を確認してください。";
  return Object.hasOwn(vrFailures, value) ? vrFailures[value] : "校正を完了できませんでした。見え方・VR入力を確認して開始し直してください。";
}

/** Describe the evidence available, never as measured real-world accuracy. */
export function vrConfidence(value) {
  switch (value) {
    case "SingleCameraUnverified": return "低信頼 — 1台のため他カメラでの確認なし。";
    case "TwoCameraConsistencyOnly": return "低信頼 — 2台間の整合性のみ確認。";
    case "IndependentMultiCamera": return "複数カメラで検証 — 他視点との観測を照合。";
    default: return "信頼性は未確認です。";
  }
}

/** A restored VR profile waits for live confirmation before output can resume. */
export function restoredVrProfile(status) {
  const cameras = availableCameras(status);
  return status?.vr_calibration?.phase === "idle" && cameras.length > 0
    && cameras.every(c => c.calibration?.state === "valid" && c.calibration.method === "vr_anchored" && c.calibration.world === "vr");
}

export function vrCalibrationInstruction(status) {
  const steamVr = status?.steamvr?.enabled === true;
  if (bodyCalibrated(status)) return bodyCalibrationInstruction({phase:"accepted"});
  if (!["collecting","solving","review"].includes(status?.vr_calibration?.phase) && ["collecting","solving","done","failed","cancelled"].includes(status?.body_calibration?.phase)) return bodyCalibrationInstruction(status.body_calibration);
  const session = status?.vr_calibration;
  if (session?.phase === "collecting") {
    const progress = array(session.progress?.cameras ?? session.progress);
    const code = progress.find(p => p.hint !== "Ready")?.hint ?? "Ready";
    if (progress.length) return hint(code, steamVr);
    return steamVr ? "SteamVRでHMDとコントローラーを追跡し、両耳と両手を映してください。" : "VRChatのOSCを有効にし、両耳と両手を映して動いてください。";
  }
  if (session?.phase === "solving") return "校正を計算中です。";
  if (session?.phase === "review") return session.result?.passed === true ? "検証に合格。信頼性を確認して採用してください。" : "検証に不合格。案内を確認して開始し直してください。";
  if (session?.phase === "failed") return vrCalibrationError(session.error, steamVr);
  if (status?.steamvr?.disabled_reason === "recalibration_required") return "VRで再校正してください。";
  if (status?.vr_space?.state === "recalibration_required") return "VR空間の変化を検出しました。出力を停止しています。VRで再校正してください。";
  const cameras = availableCameras(status);
  const calibrated = session?.phase === "accepted" || restoredVrProfile(status) || (cameras.length > 0
    && cameras.every(c => c.calibration?.state === "valid") && status?.alignment?.state === "valid");
  if (!calibrated) return "VRを装着し、頭と両手を動かしてください。";
  if (["need_camera","need_two_cameras"].includes(status?.vr_space?.reason)) return "VR空間の確認には校正済みカメラが必要です。";
  if (status?.vr_space?.state === "pending") return "保存済みの校正とVR空間を確認中。両耳と両手を映してください。";
  if (status?.floor && status.floor.state !== "ready") return floorStatus(status.floor);
  return "VRを装着し、頭と両手を動かしてください。";
}

export function floorStatus(floor) {
  if (floor?.state === "ready" && floor.source === "manual") return "手動で床の高さを設定しました。";
  if (floor?.state === "ready" && floor.source === "board") return "床のボードを基準に設定しました。";
  if (floor?.state === "ready" && floor.source === "estimated") return floor.low_confidence ? "床は暫定推定（単眼・低精度）。カメラ追加で更新されます。" : "両足の観測から床の高さを設定しました。";
  if (["need_camera","need_two_cameras"].includes(floor?.reason)) return "床の自動確認には校正済みカメラが必要です。カメラを追加するか手動設定してください。";
  if (floor?.reason === "unstable") return "足の観測が安定していません。両足を床につけて静止してください。";
  const states = {
    collecting: "床を確認中。両足を映して静止してください。",
    pending: "両足を映して静止してください。",
    estimated: "両足の観測から床の高さを設定しました。", valid: "床の高さを設定済みです。",
    ready: "床の高さを設定済みです。", manual: "手動で床の高さを設定しました。",
    board: "床のボードを基準に設定しました。", insufficient_views: "床を確認できません。両足がカメラに見えるようにしてください。",
    unstable: "足の観測が安定していません。両足を床につけて静止してください。",
    failed: "床を確認できませんでした。両足の見え方を確認するか、床の高さを手動で設定してください。",
    unavailable: "床の高さは未設定です。両足を映すか、手動設定を使ってください。",
    none: "床の高さは未設定です。",
  };
  return Object.hasOwn(states, floor?.state) ? states[floor.state] : "床の状態を確認しています。";
}

/** Restore contact points from the server, including an authoritative empty list. */
export function contactPoints(alignment, fallback = []) {
  if (alignment?.method !== "contact") return [];
  return Array.isArray(alignment.progress?.points) ? alignment.progress.points : array(fallback);
}

/** Translate placement advice without asking the person wearing VR to move. */
export function placementHint(value) {
  const joints = array(value?.joints);
  const body = joints.length === 2 && joints.includes("LeftFoot") && joints.includes("RightFoot") ? "両足" : joints.map(label).join("・") || "体";
  const sectors = { front: "正面", front_right: "右前方", right: "右側", back_right: "右後方", back: "後方", back_left: "左後方", left: "左側", front_left: "左前方" };
  const sector = Object.hasOwn(sectors, value?.sector) ? sectors[value.sector] : "別の方向";
  switch (value?.code) {
    case "SectorUncovered": return `${sector}から${body}が見えていません。カメラを追加するか向きを調整してください。`;
    case "SingleView": return `${body}は1台のカメラでしか見えていません。別の角度にカメラを追加してください。`;
    case "NarrowBaseline": return `カメラ同士の角度が近すぎます。${body}を別の角度から見られるようカメラの配置を調整してください。`;
    case "NoView": return `${body}が見えていません。カメラの向きや遮る物を確認してください。`;
    default: return "カメラ配置の情報を確認してください。";
  }
}

/** Explain output gates before exposing protocol diagnostics. */
export function oscStatus(status) {
  if (status?.osc?.disabled_reason === "steamvr_mode") return "SteamVRモード中";
  if (status?.osc?.enabled === false) return "OFF";
  const body = bodyCalibrated(status);
  if (status?.osc?.disabled_reason === "vr_not_available") return "VR入力がありません。VRChatへの送信にはVR整列が必要です。";
  if (bodyCalibrated(status) && status?.alignment?.state !== "valid") return "身体基準で追跡中。VRChatへの送信にはVR整列が必要です。";
  if (status?.output_enabled === false) return "停止中: 出力が無効です。出力を有効にしてください。";
  if (["collecting", "solving", "review", "failed"].includes(status?.vr_calibration?.phase)) return "停止中: VRでの校正と結果の採用を完了してください。";
  if (!body && status?.vr_space?.state === "recalibration_required") return "停止中: VR空間が変わったため再校正が必要です。";
  if (!body && ["need_camera","need_two_cameras"].includes(status?.vr_space?.reason)) return "停止中: VR空間の確認には校正済みカメラが必要です。";
  if (!body && status?.vr_space?.state === "pending") return "停止中: 保存済みの校正とVR空間を確認中です。";
  if (status?.floor && status.floor.state !== "ready") return "停止中: 床の確認が必要。両足を映して静止するか手動設定してください。";
  if (status?.alignment?.state !== "valid") return "停止中: VR整列が必要です。";
  if (status?.osc?.sending === true && status.output_enabled === true) return `VRChatへ送信中 (${number(status.osc.rate_hz, "Hz", 0)})`;
  if (!array(status?.cameras).some(c => c.state === "Active")) return "停止中: 使用中のカメラがありません。カメラの品質を確認してください。";
  return "停止中: VRChatの起動・OSC設定とカメラの品質を確認してください。";
}

/** Prefer the requested baseline mode only when the device supports it. */
export function defaultModeIndex(modes) {
  const index = modes.findIndex(m => m.width === 1280 && m.height === 720 && m.fps === 60);
  return index < 0 ? 0 : index;
}

/** Bound server-provided coverage geometry before building DOM cells. */
export function coverageCells(grid) {
  if (!grid || !Number.isInteger(grid.cols) || !Number.isInteger(grid.rows)
    || grid.cols < 1 || grid.cols > 16 || grid.rows < 1 || grid.rows > 16 || !Array.isArray(grid.cells)) return null;
  return { cols: grid.cols, cells: Array.from({ length: grid.cols * grid.rows }, (_, i) => grid.cells[i] === true) };
}

/** Translate known enums and retain unknown values for diagnostics. */
export function label(value) { return Object.hasOwn(labels, value) ? labels[value] : text(value); }

const downloadErrors = {
  https_required: "取得先がHTTPSではありません", redirect_refused: "転送先を拒否しました",
  http_error: "取得先へ接続できませんでした", size_overflow: "ファイルサイズが上限を超えました",
  truncated: "ファイルの取得が途中で終了しました", hash_mismatch: "ファイルの検証に失敗しました",
  io_failed: "ファイルを読み書きできませんでした", zip_invalid: "アーカイブの検証に失敗しました",
  cancelled: "取得を中断しました", unsupported_platform: "この環境での自動取得には対応していません",
  worker_failed: "取得処理が終了しました", custom_paths: "独自の保存先を指定しているため自動取得できません",
};

/** Translate download failures without interpreting diagnostics as markup. */
export function downloadError(value) { return Object.hasOwn(downloadErrors, value) ? downloadErrors[value] : text(value); }

/** Keep unknown or zero totals indeterminate instead of inventing a percentage. */
export function downloadProgress(download) {
  const bytes = value => Number.isSafeInteger(value) && value >= 0 ? value : null;
  const received = bytes(download?.received_bytes), total = bytes(download?.total_bytes);
  const fraction = received !== null && total !== null && total > 0 ? Math.min(received / total, 1) : null;
  const count = value => value === null ? "—" : `${value.toLocaleString("ja-JP")} B`;
  return { fraction, description: `取得中: ${text(download?.artifact)} / ${count(received)} / ${count(total)}${fraction === null ? "" : ` (${(fraction * 100).toFixed(1)} %)`}` };
}

/** Distinguish observed multiview results from both estimation modes. */
export function trackingMode(value) {
  const modes = { MultiView: "観測 (MultiView)", Monocular: "推定 (Monocular)", Predicted: "推定 (Predicted)" };
  return Object.hasOwn(modes, value) ? modes[value] : text(value);
}

/** Produce display-only camera cells from the admin status contract. */
export function cameraCells(camera) {
  const clock = camera.clock ?? {}, calibration = camera.calibration ?? {};
  return [text(camera.label), text(camera.key), label(camera.source), label(camera.state),
    label(camera.last_reason), number(camera.weight, "", 2), number(camera.capture_fps, "fps"),
    number(camera.inference_fps, "fps"), number(camera.freshness_ms, "ms"),
    number(camera.inference_p95_ms, "ms"), label(clock.quality), number(clock.uncertainty_ms, "ms"),
    label(calibration.state), number(calibration.reproj_median_px, "px"),
    number(calibration.reproj_p95_px, "px"), label(camera.mode),
    Array.isArray(camera.constraints) ? (camera.constraints.length ? camera.constraints.map(label).join(" / ") : "なし") : "—"];
}

/** Validate the board form and return its exact API payload. */
export function boardPayload(values) {
  const board = { board_id: values.board_id.trim(), squares_x: Number(values.squares_x),
    squares_y: Number(values.squares_y), square_m: Number(values.square_m), marker_m: Number(values.marker_m) };
  if (!board.board_id || ![board.squares_x, board.squares_y].every(v => Number.isInteger(v) && v >= 2)
    || ![board.square_m, board.marker_m].every(v => Number.isFinite(v) && v > 0)
    || board.marker_m >= board.square_m) throw new Error("ボード寸法を確認してください。マーカー辺長はマス辺長より小さくします。");
  return board;
}

/** Parse known board points and separate non-collinear fit points from validation. */
export function alignmentPayload(values) {
  const tip = [values.tip_x, values.tip_y, values.tip_z].map(v => v.trim() ? Number(v) : NaN);
  const points = values.points.trim().split(/\r?\n/).map(line => {
    const parts = line.trim().split(/\s+/);
    if (parts.length !== 4) throw new Error("各点は ID X Y Z の4項目で入力してください。");
    const xyz = parts.slice(1).map(Number);
    if (!xyz.every(Number.isFinite) || xyz[2] !== 0) throw new Error("床置きボードの点は有限の数値で、Z=0にしてください。");
    return { id: parts[0], board_xyz_m: xyz };
  });
  const validation = values.validation_ids.trim().split(/[\s,]+/).filter(Boolean);
  const ids = new Set(points.map(p => p.id));
  if (!tip.every(Number.isFinite) || ids.size !== points.length || !validation.length
    || new Set(validation).size !== validation.length || validation.some(id => !ids.has(id)))
    throw new Error("先端オフセット・重複ID・検証点IDを確認してください。");
  const fit = points.filter(p => !validation.includes(p.id));
  let nonCollinear = false;
  for (let i = 1; i < fit.length; i++) {
    for (let j = i + 1; j < fit.length; j++) {
      const a = fit[i].board_xyz_m.map((v, k) => v - fit[0].board_xyz_m[k]);
      const b = fit[j].board_xyz_m.map((v, k) => v - fit[0].board_xyz_m[k]);
      const cross = [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]];
      if (Math.hypot(...cross) > 1e-10) nonCollinear = true;
    }
  }
  if (!nonCollinear) throw new Error("検証点とは別に3点以上の非共線な対応点が必要です。");
  return { tip_offset_m: tip, points, validation_point_ids: validation };
}


const bodyFailures = {
  TooFewCameras: "全身が見えるカメラを開始してください。",
  TooFewSharedFrames: "同時に全身が見える観測が足りません。全カメラの見える範囲で収集してください。",
  InsufficientMotion: "動きが足りません。歩いて、両腕を大きく回してください。",
  InsufficientCoverage: "画面内の動く範囲が狭すぎます。全身が映る範囲で前後左右に動いてください。",
  DegenerateGeometry: "カメラの角度や動きから位置を決められません。違う方向から全身が見える配置にしてください。",
  UnstableFocal: "レンズの推定が安定しません。動く範囲を増やすか、任意のボード内部校正を使ってください。",
  HeightMissing: "身長を入力してください。",
  HeightOutOfRange: "身長は90〜230 cmの範囲で入力してください。",
  MirroredImageSuspected: "左右反転が疑われます。入力映像の鏡像設定と左右の検出を確認してください。",
  ResidualTooHigh: "別の観測と校正結果が合いません。遮る物、明るさ、カメラの固定を確認してください。",
  FloorUnobservable: "床と体の高さを確認できません。両耳から足先まで映して、脚を伸ばして3秒まっすぐ立ってください。",
  TimeUnobservable: "カメラ間の時刻差を確認できません。接続を確認して、速さや方向を変えて動いてください。",
  OptimizerNotConverged: "計算が収束しませんでした。カメラを固定し、歩く動きと腕の動きを増やして収集し直してください。",
};
/** Every body gate has its own user-facing explanation. */
export function bodyCalibrationError(code) {
  return Object.hasOwn(bodyFailures, code) ? bodyFailures[code] : Object.hasOwn(vrFailures, code) ? vrFailures[code] : "身体校正を完了できませんでした。全身の見え方を確認してやり直してください。";
}
export function bodyCalibrationHint(code) {
  const values = { AddCamera:"カメラを追加してください。", CollectMore:"全身を映して観測を追加してください。", SwingArms:"腕を大きく回してください。", WalkInFullView:"全身が映る位置で歩いてください。", Ready:"観測がそろいました。計算して検証してください。" };
  return Object.hasOwn(values,code) ? values[code] : "全身が映るようにしてください。";
}
export function bodyHeightPayload(cm) {
  const height = typeof cm === "string" && !cm.trim() ? NaN : Number(cm);
  if (!Number.isFinite(height) || height < 90 || height > 230) throw new Error(bodyFailures.HeightOutOfRange);
  return { height_m: height / 100 };
}
export function bodyCalibrated(status) {
  const cameras = availableCameras(status);
  return cameras.some(c => c.calibration?.state === "valid" && c.calibration?.world === "body_floor")
    && (status?.body_calibration?.mode === "add_camera" || !["collecting","solving","done","failed"].includes(status?.body_calibration?.phase));
}
export function bodyCalibrationInstruction(session) {
  if (session?.phase === "collecting") return session.elapsed_s < 3 ? "両耳から足先を映し、3秒まっすぐ立ってください。" : "全身が映る範囲で20〜30秒歩いて腕を回してください。";
  if (session?.phase === "solving") return "身体校正を計算しています。";
  if (session?.phase === "done") return "検証に合格。結果を確認して採用してください。";
  if (session?.phase === "failed") return session.error ? bodyCalibrationError(session.error) : "検証に不合格。理由を確認してやり直してください。";
  if (session?.phase === "cancelled") return "収集を中止しました。身長を確認して再開できます。";
  if (session?.phase === "accepted") return "校正を採用。VRMで確認できます。VRChatへの送信にはVR整列が必要です。";
  return "全身を映して収集を開始してください。";
}
