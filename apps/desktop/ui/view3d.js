/** Joint order matches mocap-core; feet with different meanings stay separate. */
export const JOINT_NAMES = Object.freeze([
  "Nose", "LeftEye", "RightEye", "LeftEar", "RightEar", "LeftShoulder", "RightShoulder",
  "LeftElbow", "RightElbow", "LeftWrist", "RightWrist", "LeftHip", "RightHip", "LeftKnee",
  "RightKnee", "LeftAnkle", "RightAnkle", "LeftBigToe", "LeftSmallToe", "LeftHeel",
  "RightBigToe", "RightSmallToe", "RightHeel", "LeftFootTip", "RightFootTip",
]);
export const BONES = Object.freeze([
  [0, 1], [0, 2], [1, 3], [2, 4], [3, 5], [4, 6], [5, 6], [5, 7], [7, 9], [6, 8], [8, 10],
  [5, 11], [6, 12], [11, 12], [11, 13], [13, 15], [12, 14], [14, 16],
  [15, 19], [19, 17], [17, 18], [18, 15], [15, 23], [16, 22], [22, 20], [20, 21], [21, 16], [16, 24],
].map(pair => Object.freeze(pair)));
/** Wrist-to-tip chains in the shared 21-point hand order. */
export const HAND_BONES = Object.freeze([1,5,9,13,17].flatMap(start=>
  [[0,start],[start,start+1],[start+1,start+2],[start+2,start+3]].map(Object.freeze)));

const list = value => Array.isArray(value) ? value : [];
const finite = value => typeof value === "number" && Number.isFinite(value);
const clamp = (value, low, high) => Math.max(low, Math.min(high, value));
const age = value => finite(value) && value >= 0 ? value : null;
const caption = (value, fallback) => typeof value === "string" ? value.slice(0, 100) : fallback;
const add = (a, b) => a.map((v, i) => v + b[i]);
const sub = (a, b) => a.map((v, i) => v - b[i]);
const mul = (a, s) => a.map(v => v * s);
const dot = (a, b) => a.reduce((s, v, i) => s + v * b[i], 0);

/** Reject absent/nonfinite geometry rather than inventing origin points. */
export function vector(value, length = 3) {
  return Array.isArray(value) && value.length === length && Array.from(value).every(v => finite(v) && Math.abs(v) <= 1e6) ? value.slice() : null;
}

/** Quality controls colour; evidence mode independently controls shape and dash. */
export function qualityStyle(quality, mode) {
  const tone = quality === "High" || quality === "Good" ? "high" : quality === "Medium" || quality === "Degraded" ? "medium" : quality === "Low" ? "low" : "lost";
  const inferred = mode === "Monocular" || mode === "Inferred";
  return { tone, visible: tone !== "lost", shape: mode === "Provisional" ? "hollow" : inferred ? "diamond" : mode === "Predicted" ? "ring" : "circle",
    dash: mode === "Provisional" ? [3, 4] : mode === "Predicted" ? [2, 5] : inferred ? [6, 4] : [] };
}

export function scoreStyle(score) {
  return qualityStyle(!finite(score) || score <= 0 || score > 1 ? "Lost" : score >= .75 ? "High" : score >= .5 ? "Medium" : "Low");
}

/** Normalise optional preview fields once at the API boundary. */
export function normalizePreview(raw) {
  const pose = value => value && vector(value.position) ? { position: vector(value.position), rotation: quaternion(value.rotation), age_ms: age(value.age_ms) } : null;
  const joints = Array.from({ length: 25 }, (_, i) => {
    const item = list(raw?.joints)[i];
    return { name: JOINT_NAMES[i], position: vector(item?.position),
      mode: ["MultiView", "Monocular", "Inferred", "Predicted", "Provisional"].includes(item?.mode) ? item.mode : undefined,
      ...qualityStyle(item?.quality, item?.mode) };
  });
  const views = list(raw?.views).slice(0, 16).filter(item => item && typeof item === "object").map((item, i) => {
    const size = vector(item.size, 2), validSize = size?.every(v => v >= 1 && v <= 32768) ? size : null;
    const imagePoints = (value,count) => Array.from({ length: count }, (_, j) => {
      const point = vector(list(value)[j]);
      return validSize && point && point[0] >= 0 && point[0] < validSize[0] && point[1] >= 0 && point[1] < validSize[1]
        && scoreStyle(point[2]).visible ? point : null;
    });
    return { key: caption(item.key, String(i)), label: caption(item.label, `カメラ ${i + 1}`), size: validSize, age_ms: age(item.age_ms),
      keypoints:imagePoints(item.keypoints,25), details:imagePoints(item.details,51) };
  });
  const head=raw?.head, headQ=quaternion(head?.rotation);
  const hands=Object.fromEntries(["left","right"].map(side=>{
    const hand=raw?.hands?.[side];
    return [side,hand && typeof hand === "object" ? { points:Array.from({length:21},(_,i)=>vector(list(hand.points)[i])),
      quality:hand.quality, mode:hand.mode, ...qualityStyle(hand.quality,hand.mode) } : null];
  }));
  return {
    world: ["vr", "board_floor", "body_floor", "provisional"].includes(raw?.world) ? raw.world : "none", demo: raw?.demo === true,
    provisional: raw?.provisional && finite(raw.provisional.joints) && raw.provisional.joints > 0
      ? { joints: clamp(Math.floor(raw.provisional.joints), 1, 25), reason: caption(raw.provisional.reason, "fill"), camera: caption(raw.provisional.camera, "") } : null,
    floor_y: finite(raw?.floor_y) && Math.abs(raw.floor_y) <= 1e6 ? raw.floor_y : 0, age_ms: age(raw?.age_ms), joints, views,
    head:headQ && ["Vr","Face","Body"].includes(head.source) ? { rotation:headQ, source:head.source,
      quality:head.quality, mode:head.mode, age_ms:age(head.age_ms), ...qualityStyle(head.quality,head.mode) } : null, hands,
    cameras: list(raw?.cameras).slice(0, 16).filter(item => item && typeof item === "object").map((item, i) => ({
      ...pose(item), label: caption(item.label, `カメラ ${i + 1}`), key: caption(item.key, String(i)), fov_deg: vector(item.fov_deg, 2),
    })),
    trackers: list(raw?.trackers).slice(0, 8).filter(item => pose(item)).map(item => ({ ...pose(item), role: caption(item.role, "トラッカー"),
      ...qualityStyle(item.quality, item.mode), rotationVisible: qualityStyle(item.rotation_quality).visible })),
    vr: Object.fromEntries(["head", "left_wrist", "right_wrist"].map(key => [key, pose(raw?.vr?.[key])])),
    truth: raw?.truth ? Array.from({ length: 25 }, (_, i) => vector(list(raw.truth.joints)[i])) : null,
  };
}

/** Direction axes anchored at the ears, with the nose as a position fallback. */
export function headAxes(data) {
  const head=data?.head;
  if (!head?.visible || !quaternion(head.rotation) || head.age_ms>1000) return [];
  const point=i=>data.joints?.[i]?.visible ? vector(data.joints[i].position) : null;
  const left=point(3), right=point(4), centre=left && right ? mul(add(left,right),.5) : point(0);
  return centre ? [["x",[.10,0,0]],["y",[0,.10,0]],["z",[0,0,-.18]]].map(([axis,v])=>({axis,start:centre,end:add(centre,rotate(v,head.rotation))})) : [];
}

export function ageLabel(value) { return age(value) === null ? "—" : `${Math.round(value)} ms`; }

/** Summary derives from visible evidence, never from zero-filled missing fields. */
const previewMessages = {
  ja: {
    empty: "動きはまだありません。",
    emptyDemo: "「動きのプレビューを開始」を押すと、骨格の動きを確認できます。",
    noCamera: "カメラを追加して取得を開始してください。機材なしで試す: tc-mocap --demo で起動。",
    uncalibrated: "未校正。2Dで検出を確認。",
    waiting: "3D関節を待っています。カメラに全身が見えるか、下の2D表示を確認してください。",
    running: "取得した姿勢を表示しています。",
    stale: "更新が止まっています。",
    worlds: { vr: "VR空間", board_floor: "床ボード基準", body_floor: "人体基準（実験的）", provisional: "仮の空間", none: "未校正" },
    stats: (count, cameras, vr, world, age, provisional) =>
      `3D関節 ${count}/25 · カメラ ${cameras}台 · VR入力 ${vr ? "あり" : "なし"} · ${world} · データ経過 ${age}${provisional ? " · 仮表示（2Dから推定・奥行きは目安）" : ""}`,
  },
  en: {
    empty: "No motion yet.",
    emptyDemo: "Select “Start motion preview” to see the skeleton move.",
    noCamera: "Add a camera and start capture, or launch the camera-free demo.",
    uncalibrated: "Waiting for 3D motion. 2D detections are available below.",
    waiting: "Waiting for 3D joints. Check the 2D views below for full-body coverage.",
    running: "Showing the tracked pose.",
    stale: "Preview updates have stopped. ",
    worlds: { vr: "VR space", board_floor: "Floor board reference", body_floor: "Body reference (experimental)", provisional: "Provisional space", none: "Uncalibrated" },
    stats: (count, cameras, vr, world, age, provisional) =>
      `3D joints ${count}/25 · Cameras ${cameras} · VR input ${vr ? "available" : "unavailable"} · ${world} · Data age ${age}${provisional ? " · Provisional view (estimated from 2D, approximate depth)" : ""}`,
  },
  "zh-CN": {
    empty: "暂无动作。",
    emptyDemo: "点击“启动动作预览”查看骨架动作。",
    noCamera: "请添加摄像头并开始采集，或启动无需摄像头的演示。",
    uncalibrated: "正在等待 3D 动作。可在下方查看 2D 检测结果。",
    waiting: "正在等待 3D 关节数据。请在下方的 2D 视图中确认全身可见。",
    running: "正在显示追踪到的姿态。",
    stale: "预览已停止更新。",
    worlds: { vr: "VR 空间", board_floor: "地面标定板基准", body_floor: "人体基准（实验性）", provisional: "临时空间", none: "未校准" },
    stats: (count, cameras, vr, world, age, provisional) =>
      `3D 关节 ${count}/25 · 摄像头 ${cameras} 台 · VR 输入${vr ? "可用" : "不可用"} · ${world} · 数据时效 ${age}${provisional ? " · 临时预览（根据 2D 推算，深度仅供参考）" : ""}`,
  },
};

export function previewSummary(data, elapsed = 0, language = "ja", demoAvailable = false) {
  const count = data.joints.filter(j => j.visible && j.position).length;
  const cameras = Math.max(data.cameras.length, data.views.length);
  const vr = Object.values(data.vr).some(Boolean);
  const ageMs = data.age_ms === null ? null : data.age_ms + Math.max(0, finite(elapsed) ? elapsed : 0);
  const stale = ageMs !== null && ageMs > 1000;
  const messages = previewMessages[language] ?? previewMessages.ja;
  const world = messages.worlds[data.world] ?? messages.worlds.none;
  const empty = !count && !cameras && !vr && data.world === "none" && !data.provisional;
  const message = !cameras ? (empty && demoAvailable ? "" : messages.noCamera)
    : data.world === "none" ? messages.uncalibrated
      : !count ? messages.waiting : messages.running;
  return { count, cameras, vr, world, stale, empty, message: stale ? messages.stale + message : message,
    text: empty ? messages.empty + (demoAvailable ? ` ${messages.emptyDemo}` : "") : messages.stats(count, cameras, vr, world, ageLabel(ageMs), data.provisional) };
}

/** Orbit eye starts in front of the subject (-Z), with Y up. */
export function defaultOrbit() { return { target: [0, 1, 0], yaw: 0, pitch: .12, distance: 4.5 }; }
export function orbitBasis(orbit) {
  const { yaw, pitch, distance, target } = orbit;
  const sy = Math.sin(yaw), cy = Math.cos(yaw), sp = Math.sin(pitch), cp = Math.cos(pitch);
  return { eye: add(target, mul([sy * cp, sp, -cy * cp], distance)),
    right: [-cy, 0, -sy], up: [-sy * sp, cp, cy * sp], forward: [-sy * cp, -sp, cy * cp] };
}
export function orbitBy(orbit, dx, dy) {
  if (![dx, dy].every(finite)) return orbit;
  return { ...orbit, yaw: (orbit.yaw + dx * .008) % (2 * Math.PI), pitch: clamp(orbit.pitch + dy * .008, -Math.PI / 2 + .01, Math.PI / 2 - .01) };
}
export function zoomBy(orbit, delta) {
  return finite(delta) ? { ...orbit, distance: clamp(orbit.distance * Math.exp(clamp(delta, -1000, 1000) * .001), .3, 100) } : orbit;
}
export function panBy(orbit, dx, dy, height) {
  if (![dx, dy, height].every(finite) || height <= 0) return orbit;
  const basis = orbitBasis(orbit), scale = 2 * orbit.distance * Math.tan(Math.PI / 8) / height;
  return { ...orbit, target: add(orbit.target, add(mul(basis.right, -dx * scale), mul(basis.up, dy * scale))) };
}
export function frameJoints(orbit, joints) {
  const points = joints.filter(j => j.visible && j.position).map(j => j.position);
  if (!points.length) return orbit;
  const low = [0, 1, 2].map(i => Math.min(...points.map(p => p[i]))), high = [0, 1, 2].map(i => Math.max(...points.map(p => p[i])));
  return { ...orbit, target: low.map((v, i) => (v + high[i]) / 2), distance: clamp(Math.hypot(...sub(high, low)) * 1.8, 2.5, 100) };
}

/** Perspective in CSS pixels; objects at/behind the near plane are omitted. */
export function project(point, orbit, width, height) {
  if (!vector(point) || !vector(orbit?.target) || ![orbit?.yaw, orbit?.pitch, orbit?.distance, width, height].every(finite)
    || width <= 0 || height <= 0 || orbit.distance <= 0) return null;
  const basis = orbitBasis(orbit), relative = sub(point, basis.eye), depth = dot(relative, basis.forward);
  if (depth < .03) return null;
  const focal = Math.min(width, height) / (2 * Math.tan(Math.PI / 8));
  return { x: width / 2 + dot(relative, basis.right) * focal / depth, y: height / 2 - dot(relative, basis.up) * focal / depth, depth };
}

/** Projects a segment after clipping it to the near plane, so lines passing the viewer stay bounded. */
export function projectSegment(a, b, orbit, width, height, near = .1) {
  if (!vector(a) || !vector(b) || !vector(orbit?.target) || !finite(orbit?.distance)) return null;
  const basis = orbitBasis(orbit), da = dot(sub(a, basis.eye), basis.forward), db = dot(sub(b, basis.eye), basis.forward);
  if (da < near && db < near) return null;
  const clip = (inside, outside, di, dout) => add(inside, mul(sub(outside, inside), (di - near) / (di - dout)));
  const start = project(da < near ? clip(b, a, db, da) : a, orbit, width, height);
  const end = project(db < near ? clip(a, b, da, db) : b, orbit, width, height);
  return start && end ? [start, end] : null;
}

export function quaternion(value) {
  const q = vector(value, 4), norm = q ? Math.hypot(...q) : 0;
  return norm > 1e-9 ? q.map(v => v / norm) : null;
}
export function rotate(point, rotation) {
  const q = quaternion(rotation);
  if (!vector(point) || !q) return null;
  const [x, y, z, w] = q, [a, b, c] = point;
  const tx = 2 * (y * c - z * b), ty = 2 * (z * a - x * c), tz = 2 * (x * b - y * a);
  return [a + w * tx + y * tz - z * ty, b + w * ty + z * tx - x * tz, c + w * tz + x * ty - y * tx];
}

/** Camera optical coordinates are +X right, +Y down, +Z forward. */
export function frustum(camera, depth = .35) {
  if (!vector(camera?.position) || !quaternion(camera.rotation) || !vector(camera.fov_deg, 2)?.every(v => v > 0 && v < 179)) return [];
  const [x, y] = camera.fov_deg.map(v => Math.tan(v * Math.PI / 360) * depth);
  return [[-x, -y, depth], [x, -y, depth], [x, y, depth], [-x, y, depth]].map(p => add(camera.position, rotate(p, camera.rotation)));
}

export function hipCentre(data) {
  const tracker = data.trackers.find(t => t.role === "Hip" && t.visible);
  if (tracker) return tracker.position;
  const left = data.joints[11], right = data.joints[12];
  return left.visible && right.visible && left.position && right.position ? mul(add(left.position, right.position), .5) : null;
}
