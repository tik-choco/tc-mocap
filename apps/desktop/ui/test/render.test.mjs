import test from "node:test";
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { number, text, flag, label, trackingMode, cameraCells, boardPayload, alignmentPayload, hint, countdown, stepCompletion, defaultModeIndex, coverageCells, downloadError, downloadProgress, steamVrStatus, steamVrError } from "../format.js";
import { verifyStatic } from "../verify-static.mjs";
import { pageHarness } from "./control.test.mjs";

test("empty camera chips show localized guidance and leave the demo preview available", async () => {
  const page = pageHarness();
  const cameras = page.status.cameras;
  page.status.cameras = [];
  page.status.demo = true;
  await page.settle();
  await page.poll();
  const chips = page.elements.get("camera-chips");
  const language = page.elements.get("language");
  const stylesheet = await readFile(new URL("../style.css", import.meta.url), "utf8");
  assert.doesNotMatch(stylesheet, /\.camera-chips\s*>\s*p\s*\{[^}]*display:\s*none/);

  for (const [code, expected] of [
    ["ja", "カメラが接続されていません。 カメラを追加してください。"],
    ["en", "No camera is connected. Add a camera."],
    ["zh-CN", "尚未连接摄像头。 请添加摄像头。"],
  ]) {
    language.value = code;
    await language.emit("change");
    const [empty] = chips.children;
    assert.equal(empty.hidden, false);
    assert.equal(empty.textContent, expected);
    assert.equal(empty.children[0].href, "#cameras");
    assert.equal(page.elements.get("demo-calibrate").hidden, false);
  }

  page.status.cameras = cameras;
  await page.poll();
  assert.equal(chips.children[0].hidden, true);
  assert.equal(chips.querySelectorAll("a").at(-1).hidden, false);
});

test("the 3D preview canvas fits narrow screens and keeps its aspect ratio", async () => {
  const stylesheet = await readFile(new URL("../style.css", import.meta.url), "utf8");
  const rule = stylesheet.match(/#preview-canvas\s*\{([^}]*)\}/);
  assert.ok(rule, "missing preview canvas rule");
  for (const declaration of [/display:\s*block/, /width:\s*100%/, /max-width:\s*960px/,
    /height:\s*auto/, /aspect-ratio:\s*2\s*\/\s*1/]) {
    assert.match(rule[1], new RegExp(`(?:^|;)\\s*${declaration.source}\\s*(?:;|$)`));
  }
});

test("the avatar file prompt and waiting announcement follow the page language", async () => {
  const messages = {
    en: ["Choose a .vrm file up to 128 MiB.", "Waiting for motion data. Showing the idle pose."],
    "zh-CN": ["请选择不超过 128 MiB 的 .vrm 文件。", "正在等待动作数据，当前显示待机姿势。"],
  };
  for (const language of Object.keys(messages)) {
    const { elements } = pageHarness({ languages: [language] });
    const selector = elements.get("language");
    const status = elements.get("avatar-status");
    const waiting = elements.get("avatar-waiting");
    const checkMessages = code => {
      for (const [index, element] of [status, waiting].entries()) {
        assert.doesNotMatch(element.textContent, /[\p{Script=Hiragana}\p{Script=Katakana}]/u);
        assert.equal(element.textContent, messages[code][index]);
      }
    };
    checkMessages(language);
    await elements.get("avatar-skeleton").emit("click");
    checkMessages(language);
    selector.value = language === "en" ? "zh-CN" : "en";
    await selector.emit("change");
    checkMessages(selector.value);
  }
});

test("missing or nonfinite measurements remain unavailable, while zero stays zero", () => {
  for (const value of [null, undefined, NaN, Infinity, -Infinity, "1"]) assert.equal(number(value, "ms"), "—");
  assert.equal(number(0, "ms"), "0.0 ms");
  assert.equal(number(1.234, "px", 2), "1.23 px");
  assert.equal(flag(null), "—");
  assert.equal(flag(false), "いいえ");
  assert.equal(flag(true), "はい");
});

test("server strings are retained as text and large device IDs never become numbers", () => {
  const serverText = "<svg><title>camera</title></svg>";
  assert.equal(text(serverText), serverText);
  assert.equal(text("18446744073709551615"), "18446744073709551615");
  assert.equal(text(null), "—");
  assert.equal(label("constructor"), "constructor");
  assert.equal(trackingMode("toString"), "toString");
});

test("download reasons have Japanese explanations and unknown codes stay text", () => {
  for (const reason of ["https_required", "redirect_refused", "http_error", "size_overflow", "truncated", "hash_mismatch",
    "io_failed", "zip_invalid", "cancelled", "unsupported_platform", "worker_failed", "custom_paths"]) {
    assert.notEqual(downloadError(reason), reason); assert.match(downloadError(reason), /[ぁ-んァ-ン一-龯]/);
  }
  assert.equal(downloadError("<b>unknown</b>"), "<b>unknown</b>"); assert.equal(downloadError(null), "—");
  assert.equal(label("downloading"), "ダウンロード中"); assert.equal(label("download_failed"), "ダウンロードに失敗");
});

test("download progress preserves zero while absent or unsafe byte counts stay unknown", () => {
  const zero = downloadProgress({ artifact: "runtime", received_bytes: 0, total_bytes: 100 });
  assert.equal(zero.fraction, 0); assert.match(zero.description, /0 B.*100 B.*0.0 %/);
  for (const total of [0, null, undefined, -1, NaN, Infinity, "100", Number.MAX_SAFE_INTEGER + 1]) {
    const value = downloadProgress({ artifact: "runtime", received_bytes: 1, total_bytes: total });
    assert.equal(value.fraction, null); assert.doesNotMatch(value.description, /%/);
  }
  assert.equal(downloadProgress(null).fraction, null);
  assert.equal(downloadProgress({ received_bytes: null, total_bytes: 100 }).fraction, null);
  assert.equal(downloadProgress({ received_bytes: 200, total_bytes: 100 }).fraction, 1);
});

test("every calibration and alignment hint has Japanese guidance", () => {
  for (const key of ["CollectMore", "MoveToUncoveredArea", "TiltMore", "MoveCloser", "MoveFarther", "HoldStill", "NoBoard", "PlaceOnFloor", "Ready", "MoveArmsWider", "TurnAround", "RaiseHands", "StepSideways"]) {
    assert.notEqual(hint(key), key); assert.match(hint(key), /[ぁ-んァ-ン一-龯]/);
  }
  assert.equal(hint("MoveToUncoveredArea"), "緑でないマスの方向へボードを動かしてください");
  assert.equal(hint("constructor"), "constructor"); assert.equal(hint(null), "—");
});

test("every SteamVR disabled reason and driver error has Japanese guidance", () => {
  for (const [disabled_reason, expected] of Object.entries({
    disabled: "停止中", emergency_stop: "緊急停止中", steamvr_not_found: "SteamVR未検出",
    not_installed: "未登録", not_registered: "未登録", restart_required: "SteamVRの再起動が必要",
    driver_not_connected: "ドライバー接続待ち", vr_not_available: "VR機器の入力待ち",
    recalibration_required: "VRで再校正が必要", floor_required: "床の確認が必要",
    vr_space_confirmation_required: "VR空間の確認待ち", alignment_required: "VR整列が必要",
    space_mismatch: "空間不一致", observations_unavailable: "カメラの観測待ち",
  })) assert.equal(steamVrStatus({ enabled: true, disabled_reason }), expected);
  for (const [code, expected] of Object.entries({
    dll_missing: "アプリと同じ場所にドライバーDLLが必要です",
    steamvr_running: "SteamVRを終了してから実行してください",
    vrpathreg_failed: "ドライバーの登録操作に失敗しました",
    io_error: "ドライバーファイルを操作できません",
    bind_failed: "SteamVRとの通信用ポートを開けません",
  })) assert.equal(steamVrError(code), expected);
  assert.equal(steamVrError(null), "");
  assert.equal(steamVrError("constructor"), "SteamVRの操作に失敗しました");
  assert.equal(steamVrStatus(null), "—");
  assert.equal(steamVrStatus({ disabled_reason: "constructor" }), "停止中");
});

test("countdown rounds up and expires without inventing an absent deadline", () => {
  assert.equal(countdown(120001, 1), 120); assert.equal(countdown(120001, 2), 120);
  assert.equal(countdown(1001, 1000), 1); assert.equal(countdown(1000, 1000), 0);
  assert.equal(countdown(999, 1000), 0);
  for (const value of [null, undefined, NaN, Infinity, "1000"]) assert.equal(countdown(value, 1), null);
});

test("completion requires reported readiness and calibration of all available cameras", () => {
  assert.ok(Object.values(stepCompletion(null)).every(done => done === false));
  const status = { link: { signaling: "connected" }, setup: { usb_inference: "ready", board: {} },
    cameras: [{ state: "Active", calibration: { state: "valid" } }], alignment: { state: "valid" }, output_enabled: true, osc: { sending: true } };
  assert.ok(Object.values(stepCompletion(status)).every(Boolean));
  status.cameras.push({ state: "Calibrating", calibration: { state: "collecting" } });
  assert.equal(stepCompletion(status).calibration, false);
  status.cameras[1].state = "Disconnected"; assert.equal(stepCompletion(status).calibration, true);
  status.cameras[0].state = "Suspended"; assert.equal(stepCompletion(status).calibration, false);
  assert.equal(stepCompletion(status).tracking, false);
  status.setup.usb_inference = "model_missing"; assert.equal(stepCompletion(status).welcome, false);
  status.cameras = []; assert.equal(stepCompletion(status).cameras, false);
});

test("USB mode preference and coverage layout are bounded", () => {
  assert.equal(defaultModeIndex([{ width: 640, height: 480, fps: 30 }, { width: 1280, height: 720, fps: 60 }]), 1);
  assert.equal(defaultModeIndex([{ width: 1280, height: 720, fps: 30 }]), 0);
  assert.equal(defaultModeIndex([]), 0);
  assert.deepEqual(coverageCells({ cols: 2, rows: 2, cells: [true, false, 1] }), { cols: 2, cells: [true, false, false, false] });
  for (const grid of [null, { cols: 0, rows: 1, cells: [] }, { cols: 10000, rows: 10000, cells: [] }, { cols: 1.1, rows: 1, cells: [] }]) assert.equal(coverageCells(grid), null);
});

test("single-camera and prediction modes cannot look like multiview observations", () => {
  assert.equal(trackingMode("MultiView"), "観測 (MultiView)");
  assert.equal(trackingMode("Monocular"), "推定 (Monocular)");
  assert.equal(trackingMode("Predicted"), "推定 (Predicted)");
  assert.equal(trackingMode(null), "—");
});

test("camera cells obey status fields and units, including missing nested readings", () => {
  const cells = cameraCells({ key: "0:1", label: "camera-a", source: "usb", state: "Active", weight: 0,
    capture_fps: 60, freshness_ms: null, clock: { quality: "Locked", uncertainty_ms: 1.2 },
    calibration: { state: "collecting", reproj_p95_px: 2.1 }, mode: "keypoints_only" });
  assert.equal(cells.length, 17);
  assert.equal(cells[5], "0.00");
  assert.equal(cells[6], "60.0 fps");
  assert.equal(cells[8], "—");
  assert.equal(cells[11], "1.2 ms");
  assert.equal(cells[12], "収集中");
  assert.equal(cells[14], "2.1 px");
  assert.ok(cameraCells({}).every(cell => cell === "—"));
  assert.equal(cameraCells({ constraints: [] })[16], "なし");
  assert.equal(cameraCells({ constraints: ["focus_unlocked", "exposure_unlocked", "white_balance_unlocked"] })[16],
    "フォーカス固定不可 / 露出固定不可 / ホワイトバランス固定不可");
});

test("board form emits the exact contract and rejects invalid dimensions", () => {
  const values = { board_id: "default", squares_x: "7", squares_y: "5", square_m: "0.04", marker_m: "0.03" };
  assert.deepEqual(boardPayload(values), { board_id: "default", squares_x: 7, squares_y: 5, square_m: 0.04, marker_m: 0.03 });
  for (const change of [{ marker_m: "0.05" }, { square_m: "0" }, { squares_x: "2.5" }, { board_id: " " }, { marker_m: "NaN" }])
    assert.throws(() => boardPayload({ ...values, ...change }));
});

const alignmentValues = { tip_x: "0", tip_y: "0", tip_z: "0.1",
  points: "p1 0 0 0\np2 0.2 0 0\np3 0 0.2 0\np4 0.2 0.2 0", validation_ids: "p4" };

test("alignment distinguishes held-out validation and preserves point payloads", () => {
  const payload = alignmentPayload(alignmentValues);
  assert.deepEqual(payload.tip_offset_m, [0, 0, 0.1]);
  assert.deepEqual(payload.validation_point_ids, ["p4"]);
  assert.deepEqual(payload.points[1], { id: "p2", board_xyz_m: [0.2, 0, 0] });
});

test("alignment rejects missing validation, duplicate IDs, malformed and collinear fit points", () => {
  for (const change of [{ validation_ids: "" }, { validation_ids: "missing" }, { validation_ids: "p4,p4" },
    { tip_x: "" }, { tip_z: "Infinity" }, { points: "p1 0 0 0\np1 1 0 0" },
    { points: "p1 0 0 0\np2 1 0 0\np3 2 0 0\np4 0 1 0" }, { points: "p1 0 0 NaN" },
    { validation_ids: "p3 p4" }, { points: "p1 0 0" }, { points: "p1 0 0 1\np2 1 0 0\np3 0 1 0\np4 1 1 0" }]) assert.throws(() => alignmentPayload({ ...alignmentValues, ...change }));
});

test("all UI files satisfy offline assets and CSP source constraints", async () => {
  assert.ok(await verifyStatic() >= 7);
});
