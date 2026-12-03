import test from "node:test";
import assert from "node:assert/strict";
import { BONES, JOINT_NAMES, vector, qualityStyle, scoreStyle, normalizePreview, previewSummary, ageLabel, defaultOrbit, orbitBasis, orbitBy, zoomBy, panBy, frameJoints, project, projectSegment, quaternion, rotate, frustum, hipCentre } from "../view3d.js";
import { previewFixture } from "./preview-fixture.mjs";
import { createPreview } from "../preview.js";

const near = (a, b) => assert.ok(Math.abs(a - b) < 1e-8, `${a} differs from ${b}`);
const front = () => ({ ...defaultOrbit(), target: [0, 0, 0], pitch: 0, distance: 4 });

test("25-joint bones are unique, bounded and cover every joint including both foot-tip definitions", () => {
  assert.equal(JOINT_NAMES.length, 25); assert.equal(new Set(JOINT_NAMES).size, 25);
  const keys = BONES.map(pair => {
    assert.equal(pair.length, 2); assert.notEqual(pair[0], pair[1]);
    for (const i of pair) assert.ok(Number.isInteger(i) && i >= 0 && i < 25);
    return pair.slice().sort((a, b) => a - b).join(":");
  });
  assert.equal(new Set(keys).size, keys.length); assert.equal(new Set(BONES.flat()).size, 25);
});

test("front perspective uses a right-handed camera on -Z with Y up and a near plane", () => {
  const orbit = front(), centre = project([0, 0, 0], orbit, 800, 600);
  near(centre.x, 400); near(centre.y, 300); near(centre.depth, 4);
  assert.ok(project([0, 1, 0], orbit, 800, 600).y < centre.y);
  // Looking at the subject from the front, its anatomical right appears at viewer left.
  assert.ok(project([1, 0, 0], orbit, 800, 600).x < centre.x);
  assert.ok(Math.abs(project([1, 0, 1], orbit, 800, 600).x - centre.x) < Math.abs(project([1, 0, 0], orbit, 800, 600).x - centre.x));
  assert.equal(project([0, 0, -4], orbit, 800, 600), null);
  assert.equal(project([0, 0, -5], orbit, 800, 600), null);
});

test("segments crossing the viewer are clipped to the near plane, not dropped or blown up", () => {
  const orbit = front(), segment = projectSegment([0, 0, 0], [0, 0, -10], orbit, 800, 600);
  assert.ok(segment); near(segment[1].depth, .1);
  assert.ok(segment.every(p => Number.isFinite(p.x) && Number.isFinite(p.y)));
  assert.equal(projectSegment([0, 0, -5], [1, 0, -6], orbit, 800, 600), null);
  const whole = projectSegment([0, 0, 0], [1, 0, 0], orbit, 800, 600);
  near(whole[1].x, project([1, 0, 0], orbit, 800, 600).x);
});

test("orbit basis is orthonormal, orbit clamps poles and zoom stays bounded", () => {
  for (const yaw of [0, 1, 3]) {
    const basis = orbitBasis({ ...front(), yaw, pitch: .5 });
    for (const v of [basis.right, basis.up, basis.forward]) near(Math.hypot(...v), 1);
    near(basis.up.reduce((s, v, i) => s + v * basis.forward[i], 0), 0);
  }
  assert.ok(orbitBy(front(), 0, 1e5).pitch < Math.PI / 2);
  assert.ok(orbitBy(front(), 0, -1e5).pitch > -Math.PI / 2);
  near(orbitBy(front(), 10, 0).yaw, .08);
  assert.ok(zoomBy(front(), -100).distance < 4); assert.ok(zoomBy(front(), 100).distance > 4);
  assert.equal(zoomBy({ ...front(), distance: .3 }, -1e9).distance, .3);
  assert.equal(zoomBy({ ...front(), distance: 100 }, 1e9).distance, 100);
  assert.deepEqual(panBy(front(), 0, 0, 600), front()); assert.ok(panBy(front(), 100, 0, 600).target[0] > 0);
});

test("framing finds the visible bounding box and hip follow uses current evidence", () => {
  const data = normalizePreview(previewFixture({ world: "vr" }));
  const framed = frameJoints(defaultOrbit(), data.joints);
  near(framed.target[0], 0); near(framed.target[1], .9);
  assert.ok(data.joints.every(j => { const p = project(j.position, framed, 900, 450); return p.x > 0 && p.x < 900 && p.y > 0 && p.y < 450; }));
  assert.deepEqual(hipCentre(data), [0, .95, 0]);
  data.trackers = []; assert.deepEqual(hipCentre(data), [0, .95, 0]);
  data.joints[11].position = null; assert.equal(hipCentre(data), null);
  assert.deepEqual(frameJoints(defaultOrbit(), []), defaultOrbit());
});

test("body-floor previews can render without VR markers or an alignment input", () => {
  const data=normalizePreview(previewFixture({world:"body_floor"}));
  assert.equal(data.world,"body_floor"); assert.ok(data.joints.every(j=>j.position));
  assert.ok(Object.values(data.vr).every(v=>v===null)); assert.match(previewSummary(data).world,/人体基準/);
});

test("provisional geometry retains a distinct hollow/dashed style, short summary and framing", async () => {
  const raw = { world:"provisional", age_ms:0, floor_y:0, provisional:{joints:2,reason:"uncalibrated",camera:"Camera 0"},
    joints:Array.from({length:25},(_,i)=>({position:i === 5 ? [-.2,1.4,0] : i === 6 ? [.2,1.4,0] : null,
      quality:i === 5 || i === 6 ? "Degraded" : "Lost",mode:"Provisional",views:1})),
    cameras:[{key:"0:0",label:"Camera 0",position:[0,1.4,-2],rotation:[0,0,1,0],fov_deg:[60,45]}] };
  const data=normalizePreview(raw), summary=previewSummary(data);
  assert.equal(data.world,"provisional"); assert.equal(data.provisional.joints,2);
  assert.equal(data.joints[5].tone,"medium"); assert.equal(data.joints[5].shape,"hollow");
  assert.deepEqual(data.joints[5].dash,[3,4]); assert.equal(summary.count,2);
  assert.match(summary.text,/仮表示（2Dから推定・奥行きは目安）/);
  const framed=frameJoints(defaultOrbit(),data.joints);
  assert.ok(project(data.joints[5].position,framed,800,400));
  assert.equal(normalizePreview({provisional:{joints:NaN}}).provisional,null);

  const elements=new Map(), calls=[], timers=new Map(); let frame=null, path=[];
  const ctx={setTransform(){},fillRect(){},strokeRect(){},beginPath(){path=[];},moveTo(){},lineTo(){},rect(){},closePath(){},fillText(){},
    arc(...args){path.push(args);},stroke(){calls.push({kind:"stroke",path:path.slice()});},fill(){calls.push({kind:"fill",path:path.slice()});},
    setLineDash(dash){calls.push({kind:"dash",dash});}};
  const element=id=>elements.get(id) || (elements.set(id,{hidden:false,checked:false,events:{},style:{},dataset:{},
    addEventListener(k,fn){this.events[k]=fn;},setAttribute(){},getContext:()=>ctx,
    getBoundingClientRect:()=>({width:800,height:400}),append(){},remove(){}}),elements.get(id));
  const document={hidden:false,getElementById:element,createElement:element,addEventListener(){}};
  const window={devicePixelRatio:1,addEventListener(){},requestAnimationFrame(fn){frame=fn;return 1;},cancelAnimationFrame(){}};
  const panel=createPreview({document,window,request:async path=>path.endsWith("preview") ? raw : {present:false},
    setTimer(fn){timers.set(fn.name,fn);return fn.name;},clearTimer(id){timers.delete(id);},now:()=>0});
  panel.setVisible(true); await timers.get("pollPreview")(); frame(50);
  assert.equal(calls.filter(c=>c.kind === "stroke" && c.path.some(a=>a[2] === 4)).length,2);
  assert.equal(calls.filter(c=>c.kind === "fill" && c.path.some(a=>a[2] === 4)).length,0);
  assert.ok(calls.some(c=>c.kind === "dash" && c.dash.join() === "3,4"));
  assert.match(element("preview-summary").textContent,/仮表示/);
  assert.equal(element("preview-calibration-link").hidden,false);
  panel.setVisible(false);
});

test("quality colour and evidence style are independent, with lost or unknown evidence hidden", () => {
  assert.equal(qualityStyle("High", "MultiView").tone, "high");
  assert.equal(qualityStyle("Medium", "Monocular").shape, "diamond");
  assert.equal(qualityStyle("Low", "Predicted").shape, "ring");
  assert.notDeepEqual(qualityStyle("High", "Monocular").dash, qualityStyle("High", "Predicted").dash);
  for (const q of [null, undefined, "Lost", "constructor"]) assert.equal(qualityStyle(q).visible, false);
  assert.equal(qualityStyle("Good").tone, "high"); assert.equal(qualityStyle("Degraded").tone, "medium");
  assert.equal(scoreStyle(.75).tone, "high"); assert.equal(scoreStyle(.5).tone, "medium"); assert.equal(scoreStyle(.1).tone, "low");
  for (const score of [0, -1, 2, null, NaN]) assert.equal(scoreStyle(score).visible, false);
});

test("summary explains uncalibrated 2D, absent cameras, VR and stale data without inventing ages", () => {
  const empty = previewSummary(normalizePreview(null));
  assert.equal(empty.count, 0); assert.equal(empty.cameras, 0); assert.equal(empty.vr, false);
  assert.match(empty.message, /カメラを追加.*tc-mocap --demo/); assert.equal(empty.text, "動きはまだありません。");
  const uncalibrated = previewSummary(normalizePreview(previewFixture({ world: "none" })));
  assert.equal(uncalibrated.count, 0); assert.equal(uncalibrated.cameras, 2); assert.equal(uncalibrated.message, "未校正。2Dで検出を確認。");
  const board = previewSummary(normalizePreview(previewFixture()));
  assert.match(board.text, /3D関節 25\/25.*カメラ 2台.*VR入力 なし.*床ボード基準/);
  const vr = previewSummary(normalizePreview(previewFixture({ world: "vr" })), 1001);
  assert.equal(vr.vr, true); assert.equal(vr.world, "VR空間"); assert.equal(vr.stale, true); assert.match(vr.message, /更新が止まっています/);
  assert.equal(previewSummary(normalizePreview({ age_ms: 1000 })).stale, false);
  assert.equal(ageLabel(0), "0 ms"); assert.equal(ageLabel(NaN), "—");
});

test("normalisation rejects null, NaN, malformed, out-of-image and missing geometry safely", () => {
  for (const raw of [null, undefined, {}, 0, "", [], { cameras: [null, 1], views: [null], joints: [null], vr: null, truth: {} }]) {
    const data = normalizePreview(raw); assert.equal(data.joints.length, 25); assert.doesNotThrow(() => previewSummary(data));
  }
  const raw = previewFixture(); raw.age_ms = NaN; raw.floor_y = Infinity; raw.joints[0].position = [0, NaN, 0]; raw.joints[1].quality = "Lost";
  raw.cameras[0].rotation = [0, 0, 0, 0]; raw.trackers[0].position = null;
  raw.views[0].keypoints = [null, [NaN, 10, 1], [10, 10, NaN], [640, 10, .9], [0, 0, .9], [20, 20, 0]];
  const data = normalizePreview(raw);
  assert.equal(data.age_ms, null); assert.equal(data.floor_y, 0); assert.equal(data.joints[0].position, null);
  assert.equal(data.joints[1].visible, false); assert.equal(data.cameras[0].rotation, null); assert.equal(data.trackers.length, 2);
  assert.equal(data.views[0].keypoints.filter(Boolean).length, 1); assert.deepEqual(data.views[0].keypoints[4], [0, 0, .9]);
  for (const value of [null, undefined, NaN, Infinity, [0, 0], [0, 0, "1"], [0, Infinity, 1]]) {
    assert.equal(vector(value), null); assert.equal(project(value, front(), 800, 600), null);
  }
  assert.equal(project([0, 0, 0], null, 800, 600), null);
  assert.equal(project([0, 0, 0], front(), 0, 600), null);
  assert.deepEqual(orbitBy(front(), NaN, 0), front()); assert.deepEqual(zoomBy(front(), NaN), front()); assert.deepEqual(panBy(front(), 1, 2, 0), front());
});

test("quaternion xyzw and optical +Z frusta transform in camera-to-world direction", () => {
  assert.deepEqual(quaternion([0, 0, 0, 2]), [0, 0, 0, 1]); assert.equal(quaternion([0, 0, 0, 0]), null);
  assert.deepEqual(rotate([1, 2, 3], [0, 0, 0, 1]), [1, 2, 3]);
  const rotated = rotate([1, 0, 0], [0, Math.SQRT1_2, 0, Math.SQRT1_2]); near(rotated[0], 0); near(rotated[2], -1);
  const camera = { position: [1, 2, 3], rotation: [0, 0, 0, 1], fov_deg: [90, 90] };
  const corners = frustum(camera, 1); assert.equal(corners.length, 4); near(corners[0][0], 0); near(corners[0][1], 1); near(corners[0][2], 4);
  const inverted = frustum({ ...camera, rotation: [0, 0, 1, 0] }, 1); near(inverted[0][0], 2); near(inverted[0][1], 3);
  for (const invalid of [null, {}, { ...camera, fov_deg: {} }, { ...camera, fov_deg: [NaN, 90] }, { ...camera, rotation: null }]) assert.deepEqual(frustum(invalid), []);
});


test("preview state follows the selected language for waiting and tracked poses", () => {
  const waiting = normalizePreview(previewFixture({ world: "none" }));
  const running = normalizePreview(previewFixture({ world: "vr" }));
  for (const [language, pending, active] of [
    ["ja", /未校正/, /取得した姿勢/],
    ["en", /Waiting for 3D motion/, /Showing the tracked pose/],
    ["zh-CN", /正在等待 3D 动作/, /正在显示追踪到的姿态/],
  ]) {
    assert.match(previewSummary(waiting, 0, language).message, pending);
    assert.match(previewSummary(running, 0, language).message, active);
  }
});
