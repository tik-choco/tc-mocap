import test from "node:test";
import assert from "node:assert/strict";
import { bodyCalibrationError, bodyCalibrationHint, bodyHeightPayload, bodyCalibrationInstruction, nextAction, stepDetails, stepCompletion, usbMode, pathLabel, contactPoints, placementHint, oscStatus, vrCalibrationInstruction, vrCalibrationError, vrConfidence, floorStatus } from "../format.js";

const ready = () => ({ link: { signaling: "connected" }, setup: { usb_inference: "ready", board: {} },
  cameras: ["camera-a", "camera-c"].map(label => ({ label, source: "usb", state: "Active", calibration: { state: "valid" } })),
  alignment: { state: "valid" }, output_enabled: true, osc: { sending: true, rate_hz: 60 }, placement: { state: "ok", hints: [] } });

test("next action follows setup gates and always separates VRChat calibration", () => {
  assert.equal(nextAction(null).step, "cameras");
  const s = ready();
  assert.match(nextAction(s).message, /トラッキング中.*Calibrate FBT/);
  s.placement.hints = [{ code: "SingleView" }]; assert.match(nextAction(s).message, /配置/);
  s.output_enabled = false; assert.match(nextAction(s).message, /停止中/);
  s.output_enabled = true;
  s.alignment.state = "none"; assert.equal(nextAction(s).step, "vr-calibration");
  s.cameras[0].calibration.state = "stale"; assert.equal(nextAction(s).step, "vr-calibration");
  s.setup.board = null; assert.equal(nextAction(s).step, "vr-calibration");
  assert.equal(nextAction(s, { pending: [{}] }).caption, "数字を確認");
  s.cameras = []; assert.equal(nextAction(s, { pending: [{}] }).caption, "カメラを追加");
  s.setup.usb_inference = "downloading"; assert.match(nextAction(s).message, /取得中/);
  s.setup.usb_inference = "download_failed"; assert.equal(nextAction(s).step, "cameras");
  s.cameras = [{ source: "pwa", state: "Active" }]; assert.equal(nextAction(s).step, "vr-calibration");
  s.cameras[0].state = "Disconnected"; assert.equal(nextAction(s).step, "cameras");
});

test("single camera suggests adding accuracy and VMC-only output remains actionable", () => {
  const s = ready(); s.cameras = s.cameras.slice(0, 1);
  assert.equal(nextAction(s).message, "2台目のカメラを追加すると精度が上がります。");
  s.vmc = {sending:true}; s.osc.sending = false;
  assert.equal(nextAction(s).step, "cameras");
  s.cameras.push({...s.cameras[0]});
  assert.equal(nextAction(s).message, "VMCで送信中。");
  s.output_enabled = false; assert.match(nextAction(s).message, /停止中/);
});

test("SteamVR status drives tracking guidance and VR input prompts", () => {
  const s = ready();
  s.osc = { sending: false, disabled_reason: "steamvr_mode" };
  s.steamvr = { enabled: true, sending: false, disabled_reason: "driver_not_connected" };
  assert.equal(nextAction(s).message, "ドライバー接続待ち");
  assert.equal(stepCompletion(s).tracking, false);
  s.steamvr = { enabled: true, sending: true, disabled_reason: null };
  assert.equal(stepDetails(s).tracking.badge, "完了");
  assert.equal(stepDetails(s).tracking.reason, "送信中");
  s.vr_calibration = { phase: "collecting", progress: [{ hint: "NeedVr" }] };
  assert.match(vrCalibrationInstruction(s), /SteamVR.*HMD.*コントローラー/);
  s.vr_calibration = { phase: "failed", error: "NeedVr" };
  assert.match(vrCalibrationInstruction(s), /SteamVR.*HMD.*コントローラー/);
});

test("step reasons retain conservative completion and explain pending work", () => {
  const s = ready(), d = stepDetails(s);
  for (const [step, done] of Object.entries(stepCompletion(s))) assert.equal(d[step].badge === "完了", done);
  assert.match(d.tracking.reason, /Calibrate FBT/);
  assert.match(d.board.reason, /定規/);
  s.cameras.push({ label: "camera-b", state: "Calibrating", calibration: { state: "collecting" } });
  assert.equal(stepDetails(s).calibration.badge, "要対応"); assert.match(stepDetails(s).calibration.reason, /camera-b/);
  assert.equal(stepDetails(s, { pending: [{}] }).cameras.badge, "要対応");
  s.cameras = []; assert.notEqual(stepDetails(s).calibration.badge, "完了");
  assert.ok(Object.values(stepDetails(null)).every(d => d.badge !== "完了"));
});

test("USB mode and authenticated path formatting do not invent missing values", () => {
  assert.equal(usbMode({ width: 1280, height: 720, fps: 60, format: "NV12" }), "1280 × 720 / 60 fps / NV12");
  assert.equal(usbMode(null), "未確認"); assert.match(usbMode({ fps: NaN }), /— fps/);
  assert.match(usbMode({ width: 640, height: 480, fps: 29.97, format: "<b>format</b>" }), /29.97 fps.*<b>format<\/b>/);
  assert.equal(pathLabel("direct"), "LAN直接");
  for (const value of ["unknown", null, undefined, "constructor"]) assert.equal(pathLabel(value), "経路不明");
});

test("contact progress overrides local points even when the server list is empty", () => {
  const local = [{ id: "local" }], points = [{ id: "saved", validation: true, samples_left: 2, samples_right: 0 }];
  assert.deepEqual(contactPoints({ method: "contact", progress: { points } }, local), points);
  assert.deepEqual(contactPoints({ method: "contact", progress: { points: [] } }, local), []);
  assert.deepEqual(contactPoints({ method: "contact", progress: null }, local), local);
  assert.deepEqual(contactPoints({ method: "auto", progress: { points } }, local), []);
  assert.deepEqual(contactPoints(null), []);
});

test("placement advice names body parts and camera adjustments without locomotion", () => {
  assert.equal(placementHint({ code: "SectorUncovered", sector: "back_right", joints: ["LeftFoot", "RightFoot"] }), "右後方から両足が見えていません。カメラを追加するか向きを調整してください。");
  assert.match(placementHint({ code: "SingleView", joints: ["LeftKnee"] }), /左膝は1台/);
  assert.match(placementHint({ code: "NarrowBaseline" }), /カメラ同士の角度が近すぎ/);
  assert.match(placementHint({ code: "NoView", joints: ["Hip"] }), /腰が見えていません/);
  for (const sector of ["front", "front_right", "right", "back_right", "back", "back_left", "left", "front_left", null, "constructor"])
    assert.doesNotMatch(placementHint({ code: "SectorUncovered", sector }), /移動|歩|体を動か/);
  assert.match(placementHint(null), /配置/);
});

test("OSC summary explains stopped output and never displays a raw target", () => {
  const s = ready(); s.osc.target = "192.0.2.1:9000";
  assert.equal(oscStatus(s), "VRChatへ送信中 (60 Hz)");
  s.osc.sending = false; assert.match(oscStatus(s), /VRChatの起動/);
  s.alignment.state = "none"; assert.match(oscStatus(s), /VR整列が必要/);
  s.output_enabled = false; assert.match(oscStatus(s), /出力が無効/);
});

test("board-less calibration gates review, floor and VR-space confirmation", () => {
  const s = ready(); s.setup.board = null;
  s.vr_calibration = { phase: "accepted" }; s.floor = { state: "ready" }; s.vr_space = { state: "confirmed" };
  assert.equal(nextAction(s).step, "tracking");
  assert.equal(stepCompletion(s)["vr-calibration"], true);
  s.vr_calibration.phase = "review"; s.vr_calibration.result = { passed: true };
  assert.equal(nextAction(s).step, "vr-calibration"); assert.match(nextAction(s).message, /採用|使って/);
  assert.equal(stepCompletion(s)["vr-calibration"], false);
  s.vr_calibration.phase = "accepted"; s.floor.state = "pending";
  assert.equal(stepCompletion(s).tracking, false); assert.match(oscStatus(s), /床/);
  s.floor.state = "ready"; s.vr_space.state = "pending";
  assert.equal(stepCompletion(s).tracking, false); assert.match(oscStatus(s), /確認中/);
  s.vr_space.reason = "need_two_cameras"; assert.match(oscStatus(s), /校正済みカメラ/);
  s.vr_space.state = "recalibration_required";
  assert.equal(stepDetails(s)["vr-calibration"].badge, "要対応"); assert.match(oscStatus(s), /再校正/);
  assert.match(vrCalibrationInstruction(s), /再校正/);
});

test("VR calibration hints, failures and confidence explain limits in Japanese", () => {
  for (const key of ["NeedVr", "KeepEarsVisible", "MoveHandsToImageEdges", "StepCloser", "StepFarther", "RotateWrists", "RaiseAndLowerHands", "TurnHead"])
    assert.notEqual(vrCalibrationInstruction({ vr_calibration: { phase: "collecting", progress: [{ hint: key }] } }), key);
  assert.match(vrCalibrationInstruction({ vr_calibration: { phase: "solving" } }), /計算/);
  assert.match(vrCalibrationError("TimeUnobservable"), /時刻差/);
  assert.match(vrCalibrationError("Capacity"), /収集上限/);
  assert.doesNotMatch(vrCalibrationError("<b>secret</b>"), /secret/);
  assert.match(vrConfidence("SingleCameraUnverified"), /低信頼.*1台/);
  assert.match(vrConfidence("TwoCameraConsistencyOnly"), /低信頼.*2台/);
  assert.match(vrConfidence("IndependentMultiCamera"), /他視点.*観測/);
  assert.match(floorStatus({ state: "pending", reason: "need_camera" }), /校正済みカメラ/);
});

test("backend collection failures distinguish explicit limits and changed inputs", () => {
  const codes = ["collection_queue_capacity", "collection_capacity", "collection_timeout", "capture_time_changed",
    "invalid_detection", "camera_or_timestamp_changed", "camera_changed", "detection_model_changed", "solver_failed"];
  for (const code of codes) {
    const message = vrCalibrationError(code);
    assert.notEqual(message, vrCalibrationError("unknown"), code);
    assert.match(message, /開始し直して/, code);
    assert.equal(vrCalibrationInstruction({ vr_calibration: { phase: "failed", error: code } }), message);
  }
  assert.match(vrCalibrationError("collection_queue_capacity"), /受け取り.*収集上限/);
  assert.match(vrCalibrationError("collection_capacity"), /収集上限/);
  assert.match(vrCalibrationError("collection_timeout"), /時間の上限/);
});

test("restored VR profiles wait for space and floor confirmation without requiring another solve", () => {
  const s = ready(); s.setup.board = null;
  s.cameras = s.cameras.slice(0, 1);
  s.vr_calibration = { phase: "idle", progress: [], result: null };
  s.cameras[0].calibration = { method: "vr_anchored", world: "vr", state: "valid" };
  s.alignment.state = "invalid"; s.vr_space = { state: "pending" }; s.floor = { state: "pending" };
  assert.equal(nextAction(s).step, "vr-calibration");
  assert.equal(nextAction(s).caption, "確認状態を見る");
  assert.match(nextAction(s).message, /保存済み.*確認中/);
  assert.match(stepDetails(s)["vr-calibration"].reason, /保存済み.*確認中/);
  assert.equal(stepDetails(s)["vr-calibration"].badge, "要対応");
  assert.doesNotMatch(vrCalibrationInstruction(s), /頭と両手を動かして/);
  s.vr_space.state = "confirmed";
  assert.match(vrCalibrationInstruction(s), /床|両足/);
  s.floor.state = "ready"; s.alignment.state = "valid";
  assert.equal(stepCompletion(s)["vr-calibration"], true);
  assert.equal(nextAction(s).step, "cameras");
  s.cameras[0].calibration = { method: "board", world: "board_floor", state: "valid" };
  s.alignment.state = "invalid"; s.vr_space.state = "pending";
  assert.match(vrCalibrationInstruction(s), /頭と両手を動かして/);
});

test("body gates translate, height uses cm, and preview completes without VR", () => {
  for (const code of ["TooFewCameras","TooFewSharedFrames","InsufficientMotion","InsufficientCoverage","DegenerateGeometry","UnstableFocal","HeightMissing","HeightOutOfRange","MirroredImageSuspected","ResidualTooHigh","FloorUnobservable","TimeUnobservable","OptimizerNotConverged"]) {
    assert.match(bodyCalibrationError(code),/[ぁ-んァ-ン一-龯]/);
    assert.notEqual(bodyCalibrationError(code),bodyCalibrationError("unknown"));
  }
  for(const code of ["AddCamera","CollectMore","SwingArms","WalkInFullView","Ready"]) assert.match(bodyCalibrationHint(code),/[ぁ-んァ-ン一-龯]/);
  assert.deepEqual(bodyHeightPayload("170"),{height_m:1.7});
  for(const cm of ["",NaN,89,231,Infinity]) assert.throws(()=>bodyHeightPayload(cm));
  const body={cameras:[0,1].map(i=>({key:"0:"+i,state:"Active",calibration:{state:"valid",world:"body_floor"}})),
    body_calibration:{phase:"accepted"},alignment:{state:"none"},vr_space:{state:"pending"},floor:{state:"ready"},osc:{sending:false,disabled_reason:"vr_not_available"}};
  assert.equal(stepCompletion(body)["vr-calibration"],true);
  body.setup={usb_inference:"model_missing"};
  assert.equal(nextAction(body).step,"preview"); assert.match(nextAction(body).message,/VRM.*VR整列/);
  assert.match(oscStatus(body),/VR入力がありません/);
  body.output_enabled=true; body.alignment.state="valid"; body.osc={sending:true,rate_hz:60};
  assert.match(oscStatus(body),/VRChatへ送信中/);
  assert.match(nextAction(body).message,/Calibrate FBT/);
  assert.match(bodyCalibrationInstruction({phase:"collecting",elapsed_s:1}),/3秒まっすぐ/);
  assert.match(bodyCalibrationInstruction({phase:"collecting",elapsed_s:5}),/歩いて腕/);
});
