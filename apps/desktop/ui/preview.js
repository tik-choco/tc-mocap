import { BONES, HAND_BONES, headAxes, normalizePreview, previewSummary, ageLabel, scoreStyle, defaultOrbit, orbitBy, zoomBy, panBy, frameJoints, project, projectSegment, rotate, frustum, hipCentre } from "./view3d.js";
import { createAvatarPanel } from "./avatar.js";

const previewErrors = {
  ja: { unsupported: "このバージョンはプレビューに未対応です。アプリを更新してください。", unavailable: "プレビューの取得に失敗しました。接続を確認してください。" },
  en: { unsupported: "Update the app to use the preview.", unavailable: "Could not load the preview. Check the connection." },
  "zh-CN": { unsupported: "请更新应用以使用预览。", unavailable: "无法加载预览，请检查连接。" },
};

/** Canvas-only preview. Requests use the page's guarded admin helper. */
export function createPreview({ document: doc, window: win, request, binaryRequest, avatarFilePrompt, demoFailure,
  setTimer = globalThis.setTimeout, clearTimer = globalThis.clearTimeout, now = () => performance.now() }) {
  const $ = id => doc.getElementById(id), canvas = $("preview-canvas"), section = $("preview");
  let data = normalizePreview(null), orbit = defaultOrbit(), visible = false, running = false;
  let timer = null, animation = null, controller = null, received = null, lastPoll = -Infinity, lastDraw = -Infinity;
  let generation = 0, framed = false, previousWorld = "none", failed = false, unsupported = false;
  const rows = new Map(), pointers = new Map();
  let viewMode = "skeleton", lastAvatarDraw = null;
  const avatar = createAvatarPanel({ document:doc, window:win, request, binaryRequest, avatarFilePrompt,
    modeChanged:mode => { viewMode = mode; lastAvatarDraw = null; } });
  const active = () => visible && !doc.hidden;
  const reset = () => {
    orbit = data.world === "vr" || data.world === "provisional" ? frameJoints(defaultOrbit(), data.joints) : defaultOrbit();
    framed = data.joints.some(j => j.visible && j.position);
  };
  function setSummary() {
    const language = doc.documentElement?.lang ?? "ja";
    const summary = previewSummary(data, received !== null ? now() - received : 0, language, !$("demo-calibrate").hidden);
    const summaryElement = $("preview-summary");
    summaryElement.lang = language;
    summaryElement.textContent = summary.text;
    const errors = previewErrors[doc.documentElement?.lang] ?? previewErrors.ja;
    const demoError = demoFailure?.();
    const message = demoError || (failed ? errors[unsupported ? "unsupported" : "unavailable"] : summary.message);
    const state = $("preview-state");
    if (state.textContent !== message) state.textContent = message;
    state.hidden = !message;
    state.className = demoError || failed || summary.stale ? "notice warn" : "notice";
    $("preview-add-camera").hidden = summary.cameras > 0;
    $("preview-calibration-link").hidden = summary.cameras === 0 || !["none", "provisional"].includes(data.world);
    $("preview-truth-control").hidden = !data.truth;
  }
  async function pollPreview() {
    if (!active() || controller || unsupported) return;
    const own = new AbortController(), version = generation; controller = own; lastPoll = now();
    try {
      const value = await request("/api/admin/preview", "GET", undefined, own.signal);
      if (own.signal.aborted || version !== generation || !active()) return;
      if (!value || typeof value !== "object" || Array.isArray(value)) throw new Error("プレビューの応答を待っています。");
      data = normalizePreview(value); received = now(); failed = false;
      if (data.world !== previousWorld) { framed = false; previousWorld = data.world; }
      if (["vr", "provisional"].includes(data.world) && !framed && data.joints.some(j => j.visible && j.position)) reset();
      updateViews(); setSummary();
    } catch (error) {
      if (own.signal.aborted || version !== generation || !active()) return;
      unsupported = error.status === 404;
      failed = true;
      setSummary();
    } finally {
      if (controller === own) controller = null;
      if (version === generation && active() && !unsupported) timer = setTimer(pollPreview, 120);
    }
  }
  function sync() {
    const next = active();
    avatar.setVisible(visible);
    if (next === running) return;
    running = next; lastAvatarDraw = null; generation++; clearTimer(timer); timer = null;
    controller?.abort(); controller = null;
    if (animation !== null) win.cancelAnimationFrame?.(animation);
    animation = null; pointers.clear();
    if (next) {
      unsupported = false;
      timer = setTimer(pollPreview, Math.max(0, 120 - (now() - lastPoll)));
      animation = win.requestAnimationFrame?.(render);
    }
  }
  const token = (name, fallback) => win.getComputedStyle?.(section).getPropertyValue(`--preview-${name}`).trim() || fallback;
  function palette() {
    return { background: token("background", "#f4f8fa"), grid: token("grid", "#cedbdd"), ink: token("ink", "#29454c"),
      high: token("high", "#007f79"), medium: token("medium", "#a56800"), low: token("low", "#b44059"),
      camera: token("camera", "#6269ae"), vr: token("vr", "#9339a5"), x: token("x", "#ce4454"), y: token("y", "#33824d"), z: token("z", "#397ad1") };
  }
  function surface(target) {
    const context = target.getContext?.("2d"); if (!context) return null;
    const box = target.getBoundingClientRect(), width = box.width, height = box.height;
    if (!width || !height) return null;
    const ratio = Math.min(3, Math.max(1, win.devicePixelRatio || 1));
    const w = Math.round(width * ratio), h = Math.round(height * ratio);
    if (target.width !== w || target.height !== h) { target.width = w; target.height = h; }
    context.setTransform(ratio, 0, 0, ratio, 0, 0);
    return { context, width, height };
  }
  function draw3d(colours) {
    const surface3d = surface(canvas); if (!surface3d) return;
    const { context: ctx, width, height } = surface3d;
    if ($("preview-follow").checked) { const centre = hipCentre(data); if (centre) orbit = { ...orbit, target: centre }; }
    ctx.fillStyle = colours.background; ctx.fillRect(0, 0, width, height);
    const objects = [], at = point => project(point, orbit, width, height);
    const line = (a, b, colour, lineWidth = 1, dash = [], opacity = 1) => {
      const segment = projectSegment(a, b, orbit, width, height); if (!segment) return;
      const [start, end] = segment;
      objects.push({ kind: "line", start, end, depth: (start.depth + end.depth) / 2, colour, lineWidth, dash, opacity });
    };
    const marker = (position, colour, shape = "circle", radius = 4, text = "", opacity = 1) => {
      const point = at(position); if (point) objects.push({ kind: "point", ...point, colour, shape, radius, text, opacity });
    };
    const floor = data.floor_y, gridX = Math.round(orbit.target[0]), gridZ = Math.round(orbit.target[2]);
    for (let i = -4; i <= 4; i++) {
      line([gridX + i, floor, gridZ - 4], [gridX + i, floor, gridZ + 4], colours.grid);
      line([gridX - 4, floor, gridZ + i], [gridX + 4, floor, gridZ + i], colours.grid);
    }
    const origin = [0, floor, 0];
    for (const [end, colour, text] of [[[1, floor, 0], colours.x, "X"], [[0, floor + 1, 0], colours.y, "Y"], [[0, floor, 1], colours.z, "Z"]]) {
      line(origin, end, colour, 2); marker(end, colour, "circle", 2, text);
    }
    if (data.truth && $("preview-truth").checked) {
      for (const [a, b] of BONES) if (data.truth[a] && data.truth[b]) line(data.truth[a], data.truth[b], colours.ink, 3, [4, 4], .22);
    }
    for (const [a, b] of BONES) {
      const first = data.joints[a], second = data.joints[b];
      if (first.visible && first.position && second.visible && second.position) {
        const tones = ["high", "medium", "low"], tone = tones[Math.max(tones.indexOf(first.tone), tones.indexOf(second.tone))];
        const dash = first.shape === "hollow" ? first.dash : second.shape === "hollow" ? second.dash : first.dash.length ? first.dash : second.dash;
        line(first.position, second.position, colours[tone], 2.5, dash);
      }
    }
    for (const joint of data.joints) if (joint.visible && joint.position) marker(joint.position, colours[joint.tone], joint.shape);
    for (const hand of Object.values(data.hands)) if (hand?.visible) {
      for (const [a,b] of HAND_BONES) if (hand.points[a] && hand.points[b]) line(hand.points[a],hand.points[b],colours[hand.tone],1,hand.dash);
      for (const point of hand.points) if (point) marker(point,colours[hand.tone],hand.shape,2);
    }
    for (const axis of headAxes(data)) line(axis.start,axis.end,colours[axis.axis],2);
    for (const tracker of data.trackers) {
      if (!tracker.visible) continue;
      const text = tracker.role === "Hip" ? "腰" : tracker.role === "LeftFoot" ? "左足" : tracker.role === "RightFoot" ? "右足" : tracker.role;
      marker(tracker.position, colours.ink, "square", 5, text + (tracker.rotationVisible && tracker.rotation ? "" : "（回転不明）"));
      if (tracker.rotationVisible && tracker.rotation) {
        for (const [axis, colour] of [[[.16, 0, 0], colours.x], [[0, .16, 0], colours.y], [[0, 0, .16], colours.z]]) {
          const rotated = rotate(axis, tracker.rotation), end = rotated.map((v, i) => v + tracker.position[i]);
          line(tracker.position, end, colour, 2.5);
        }
      }
    }
    for (const camera of data.cameras) {
      if (!camera.position) continue;
      marker(camera.position, colours.camera, "square", 4, camera.label);
      const corners = frustum(camera);
      corners.forEach((corner, i) => { line(camera.position, corner, colours.camera); line(corner, corners[(i + 1) % 4], colours.camera); });
    }
    // VR poses use the VR frame; overlaying them on an unaligned board would be misleading.
    if (data.world === "vr") for (const [key, text] of [["head", "VR 頭"], ["left_wrist", "VR 左手首"], ["right_wrist", "VR 右手首"]]) {
      const pose = data.vr[key]; if (pose) marker(pose.position, colours.vr, "cross", 7, text, pose.age_ms > 1000 ? .35 : 1);
    }
    objects.sort((a, b) => b.depth - a.depth);
    for (const object of objects) {
      ctx.globalAlpha = object.opacity; ctx.strokeStyle = object.colour; ctx.fillStyle = object.colour;
      ctx.lineWidth = object.lineWidth || 2; ctx.setLineDash(object.dash || []); ctx.beginPath();
      if (object.kind === "line") {
        ctx.moveTo(object.start.x, object.start.y); ctx.lineTo(object.end.x, object.end.y); ctx.stroke();
      } else {
        const { x, y, radius: r, shape } = object;
        if (shape === "diamond") { ctx.moveTo(x, y - r - 1); ctx.lineTo(x + r + 1, y); ctx.lineTo(x, y + r + 1); ctx.lineTo(x - r - 1, y); ctx.closePath(); ctx.stroke(); }
        else if (shape === "square") ctx.strokeRect(x - r, y - r, 2 * r, 2 * r);
        else if (shape === "cross") { ctx.moveTo(x - r, y); ctx.lineTo(x + r, y); ctx.moveTo(x, y - r); ctx.lineTo(x, y + r); ctx.stroke(); }
        else { ctx.arc(x, y, r, 0, 2 * Math.PI); if (shape === "ring" || shape === "hollow") ctx.stroke(); else ctx.fill(); }
        if (object.text) { ctx.font = "12px system-ui, sans-serif"; ctx.fillText(object.text, x + r + 5, y - 6); }
      }
    }
    ctx.globalAlpha = 1; ctx.setLineDash([]);
  }
  function updateViews() {
    const retained = new Set();
    data.views.forEach((view, i) => {
      const key = `${view.key}:${i}`; retained.add(key);
      if (rows.has(key)) return;
      const root = doc.createElement("article"), heading = doc.createElement("h4"), info = doc.createElement("p"), image = doc.createElement("canvas");
      root.className = "preview-camera"; image.className = "preview-2d";
      image.setAttribute("role", "img"); root.append(heading, info, image); $("preview-views").append(root);
      rows.set(key, { root, heading, info, image });
    });
    for (const [key, row] of rows) if (!retained.has(key)) { row.root.remove(); rows.delete(key); }
    $("preview-views-empty").hidden = data.views.length > 0;
  }
  function drawViews(colours) {
    data.views.forEach((view, i) => {
      const row = rows.get(`${view.key}:${i}`); if (!row) return;
      const count = view.keypoints.filter(Boolean).length, elapsed = received !== null ? now() - received : 0;
      const ageMs = view.age_ms === null ? null : view.age_ms + elapsed;
      row.heading.textContent = view.label; row.info.textContent = `検出 ${count}/25 · 経過 ${ageLabel(ageMs)}${ageMs > 1000 ? " · 更新が止まっています" : ""}${view.size ? "" : " · 画像サイズ不明"}`;
      row.image.setAttribute("aria-label", `${view.label}の2D骨格、検出 ${count}/25`);
      // Intrinsic dimensions establish the aspect ratio; CSS limits the displayed width.
      const [w, h] = view.size || [640, 480];
      if (row.image.dataset.size !== `${w}:${h}`) { row.image.width = w; row.image.height = h; row.image.dataset.size = `${w}:${h}`; }
      const result = surface(row.image); if (!result) return;
      const { context: ctx, width, height } = result;
      ctx.fillStyle = colours.background; ctx.fillRect(0, 0, width, height);
      if (!view.size) return;
      const xy = p => [(p[0] + .5) * width / w, (p[1] + .5) * height / h];
      ctx.lineWidth = 2;
      for (const [a, b] of BONES) {
        const first = view.keypoints[a], second = view.keypoints[b]; if (!first || !second) continue;
        ctx.strokeStyle = colours[scoreStyle(Math.min(first[2], second[2])).tone]; ctx.beginPath();
        ctx.moveTo(...xy(first)); ctx.lineTo(...xy(second)); ctx.stroke();
      }
      for (const point of view.keypoints) if (point) {
        ctx.fillStyle = colours[scoreStyle(point[2]).tone]; ctx.beginPath(); ctx.arc(...xy(point), 3, 0, Math.PI * 2); ctx.fill();
      }
      ctx.lineWidth = 1;
      for (const offset of [0,21]) for (const [a,b] of HAND_BONES) {
        const first=view.details[offset+a], second=view.details[offset+b]; if (!first || !second) continue;
        ctx.strokeStyle=colours[scoreStyle(Math.min(first[2],second[2])).tone]; ctx.beginPath();
        ctx.moveTo(...xy(first)); ctx.lineTo(...xy(second)); ctx.stroke();
      }
      for (const point of view.details) if (point) {
        ctx.fillStyle=colours[scoreStyle(point[2]).tone]; ctx.beginPath(); ctx.arc(...xy(point),1.5,0,Math.PI*2); ctx.fill();
      }
    });
  }
  function render(time) {
    if (!active()) return;
    if (viewMode === "vrm") {
      const elapsed = received === null ? 0 : Math.max(0,now()-received);
      avatar.render({ ...data,age_ms:data.age_ms === null ? null : data.age_ms+elapsed },lastAvatarDraw === null ? 0 : (time-lastAvatarDraw)/1000);
      lastAvatarDraw = time;
    }
    if (time - lastDraw >= 33) { const colours = palette(); if (viewMode === "skeleton") draw3d(colours); drawViews(colours); setSummary(); lastDraw = time; }
    animation = win.requestAnimationFrame?.(render);
  }
  for (const [id, yaw, pitch] of [["preview-front", 0, 0], ["preview-side", Math.PI / 2, 0], ["preview-top", 0, Math.PI / 2 - .01]]) {
    $(id).addEventListener("click", () => { orbit = { ...orbit, yaw, pitch }; });
  }
  $("preview-reset").addEventListener("click", reset);
  canvas.addEventListener("dblclick", reset);
  canvas.addEventListener("contextmenu", event => event.preventDefault());
  canvas.addEventListener("wheel", event => { if (!active()) return; event.preventDefault(); orbit = zoomBy(orbit, event.deltaY); }, { passive: false });
  canvas.addEventListener("keydown", event => {
    const deltas = { ArrowLeft: [-8, 0], ArrowRight: [8, 0], ArrowUp: [0, 8], ArrowDown: [0, -8] };
    if (Object.hasOwn(deltas, event.key)) { event.preventDefault(); orbit = orbitBy(orbit, ...deltas[event.key]); }
    else if (event.key === "+" || event.key === "=") { event.preventDefault(); orbit = zoomBy(orbit, -120); }
    else if (event.key === "-") { event.preventDefault(); orbit = zoomBy(orbit, 120); }
    else if (event.key === "Home") { event.preventDefault(); reset(); }
  });
  canvas.addEventListener("pointerdown", event => {
    if (!active() || ![0, 2].includes(event.button)) return;
    canvas.focus(); canvas.setPointerCapture(event.pointerId);
    pointers.set(event.pointerId, { x: event.clientX, y: event.clientY, pan: event.shiftKey || event.button === 2 });
  });
  canvas.addEventListener("pointermove", event => {
    const previous = pointers.get(event.pointerId); if (!previous || !active()) return;
    const dx = event.clientX - previous.x, dy = event.clientY - previous.y;
    const other = [...pointers.entries()].find(([key]) => key !== event.pointerId)?.[1];
    if (other) {
      const before = Math.hypot(previous.x - other.x, previous.y - other.y), after = Math.hypot(event.clientX - other.x, event.clientY - other.y);
      if (before > 1 && after > 1) orbit = zoomBy(orbit, Math.log(before / after) * 1000);
      orbit = panBy(orbit, dx / 2, dy / 2, canvas.clientHeight);
    } else orbit = previous.pan || event.shiftKey ? panBy(orbit, dx, dy, canvas.clientHeight) : orbitBy(orbit, dx, dy);
    pointers.set(event.pointerId, { ...previous, x: event.clientX, y: event.clientY });
  });
  for (const event of ["pointerup", "pointercancel", "lostpointercapture"]) canvas.addEventListener(event, e => pointers.delete(e.pointerId));
  doc.addEventListener("visibilitychange", sync);
  win.addEventListener("pagehide", () => { visible = false; sync(); });
  win.addEventListener("pageshow", () => { visible = !section.hidden; sync(); });
  setSummary();
  return { updateSummary: setSummary, setVisible(value) { visible = Boolean(value); sync(); }, refresh() { if (active() && !controller) { clearTimer(timer); timer = setTimer(pollPreview, Math.max(0, 120 - (now() - lastPoll))); } } };
}
