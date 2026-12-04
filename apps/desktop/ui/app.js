import { bodyCalibrationError, bodyCalibrationHint, bodyHeightPayload, bodyCalibrationInstruction, bodyCalibrated, number, text, flag, label, trackingMode, boardPayload, alignmentPayload, hint, countdown, nextAction, stepDetails, defaultModeIndex, coverageCells, downloadError, downloadProgress, usbMode, pathLabel, contactPoints, placementHint, oscStatus, vrCalibrationInstruction, vrCalibrationError, vrConfidence, floorStatus, restoredVrProfile } from "./format.js";
import { createPreview } from "./preview.js";
import { accuracyLabel, accuracyRegions, vmcStatus, steamVrStatus, steamVrError } from "./format.js";

const copy = {
  "ja": {
    "title": "tc-mocap セットアップ",
    "language": "言語",
    "skip-preview": "プレビューへ",
    "demo-calibrate": "動きのプレビューを開始",
    "preview-details-label": "詳細",
    "settings-label": "設定",
    "privacy-label": "プライバシー",
    "emergency": "緊急停止",
    "hand-model-label": "指モデル未取得",
    "hand-model-download": "取得",
    "next-action": "次にやること",
    "camera-chips": "カメラ",
    "cameraState": { ok: "正常", warn: "要確認", bad: "エラー" },
    "preview": "3Dプレビュー",
    "avatar-status": "128 MiB以下の .vrm を選んでください。",
    "avatar-waiting": "動きのデータを待っています — 待機姿勢で表示中",
    "preview-canvas": "3D骨格・カメラ配置のプレビュー。矢印キーで回転、プラスとマイナスで拡大縮小、Homeでリセット",
    "demoReady": "カメラやVR機器なしでデモの動きを確認できます。",
    "demoStarting": "デモのプレビューを準備しています…",
    "demoRunning": "3Dプレビューでデモの動きを確認できます。",
    "demoFailed": "プレビューを開始できませんでした。もう一度お試しください。",
    "connecting": "接続を確認しています。",
    "disconnected": "PCとの接続を確認してください。",
    "stopped": "停止中です。",
    "pairing": "スマホの番号を確認してください。",
    "checkCamera": "カメラを確認してください。",
    "addCamera": "カメラを追加してください。",
    "noCamera": "カメラが接続されていません。",
    "calibrate": "校正を進めてください。",
    "motion": "動きを確認できます。",
    "tracking": "追跡中です。",
    "checkOutput": "出力を確認してください。",
    "actionError": "操作に失敗しました。設定を確認してください。",
    "cameras": "カメラ",
    "vr-calibration": "校正",
    "trackingCaption": "出力",
    "showPreview": "表示",
  },
  "en": {
    "title": "tc-mocap Setup",
    "language": "Language",
    "skip-preview": "Skip to preview",
    "demo-calibrate": "Start motion preview",
    "preview-details-label": "Details",
    "settings-label": "Settings",
    "privacy-label": "Privacy",
    "emergency": "Emergency stop",
    "hand-model-label": "Hand model missing",
    "hand-model-download": "Download",
    "next-action": "Next action",
    "camera-chips": "Cameras",
    "cameraState": { ok: "OK", warn: "Check", bad: "Error" },
    "preview": "3D preview",
    "avatar-status": "Choose a .vrm file up to 128 MiB.",
    "avatar-waiting": "Waiting for motion data. Showing the idle pose.",
    "preview-canvas": "3D skeleton and camera layout. Use arrow keys to rotate, plus and minus to zoom, and Home to reset.",
    "demoReady": "Start the demo without a camera or VR equipment.",
    "demoStarting": "Preparing motion preview…",
    "demoRunning": "Motion preview started. Watch the skeleton move.",
    "demoFailed": "Could not start the preview. Try again.",
    "connecting": "Connecting…",
    "disconnected": "Check the connection to this PC.",
    "stopped": "Output is stopped.",
    "pairing": "Confirm the code on your phone.",
    "checkCamera": "Check your cameras.",
    "addCamera": "Add a camera.",
    "noCamera": "No camera is connected.",
    "calibrate": "Continue calibration.",
    "motion": "Motion is available to preview.",
    "tracking": "Tracking is active.",
    "checkOutput": "Check the output.",
    "actionError": "Action failed. Check Settings.",
    "cameras": "Cameras",
    "vr-calibration": "Calibration",
    "trackingCaption": "Output",
    "showPreview": "Show preview",
  },
  "zh-CN": {
    "title": "tc-mocap 设置",
    "language": "语言",
    "skip-preview": "跳转到预览",
    "demo-calibrate": "启动动作预览",
    "preview-details-label": "详情",
    "settings-label": "设置",
    "privacy-label": "隐私",
    "emergency": "紧急停止",
    "hand-model-label": "缺少手部模型",
    "hand-model-download": "下载",
    "next-action": "下一步",
    "camera-chips": "摄像头",
    "cameraState": { ok: "正常", warn: "需检查", bad: "错误" },
    "preview": "3D 预览",
    "avatar-status": "请选择不超过 128 MiB 的 .vrm 文件。",
    "avatar-waiting": "正在等待动作数据，当前显示待机姿势。",
    "preview-canvas": "3D 骨架和摄像头布局。方向键旋转，加号和减号缩放，Home 键重置。",
    "demoReady": "无需摄像头或 VR 设备即可体验演示。",
    "demoStarting": "正在准备动作预览…",
    "demoRunning": "动作预览已启动。请观看骨架动作。",
    "demoFailed": "无法启动预览，请重试。",
    "connecting": "正在连接…",
    "disconnected": "请检查与此电脑的连接。",
    "stopped": "输出已停止。",
    "pairing": "请确认手机上的验证码。",
    "checkCamera": "请检查摄像头。",
    "addCamera": "请添加摄像头。",
    "noCamera": "尚未连接摄像头。",
    "calibrate": "请继续校准。",
    "motion": "可以预览动作。",
    "tracking": "正在追踪。",
    "checkOutput": "请检查输出。",
    "actionError": "操作失败，请检查设置。",
    "cameras": "摄像头",
    "vr-calibration": "校准",
    "trackingCaption": "输出",
    "showPreview": "查看预览",
  },
};

startPage();

function startPage() {
  const $ = id => document.getElementById(id);
  const state = { status: null, pairing: null, qrKey: null, qrUrl: null, qrRequest: null,
    boardUrl: null, boardRequest: null, boardLoaded: false, boardVersion: null, currentStep: "preview",
    bodyMode: false, points: [], reachable: false, connectionChecked: false, usbRows: [], timer: null, inviteTimer: null, poll: null, refreshRequested: false };
  const steps = ["cameras", "vr-calibration", "tracking"];
  const titles = ["カメラを追加", "校正方法を選ぶ", "追跡"];
  const optionalSteps = ["welcome", "board", "calibration", "alignment"];
  const optionalTitles = ["接続の準備とプライバシー", "ボードを印刷", "内部校正・床のボード", "床基準からVRへ整列"];
  const list = value => Array.isArray(value) ? value : [];
  const set = (id, value) => { $(id).textContent = value; };
  const encoded = value => encodeURIComponent(String(value));
  const node = (tag, value, className) => {
    const result = document.createElement(tag);
    if (value !== undefined) result.textContent = value;
    if (className) result.className = className;
    return result;
  };
  const disable = (control, unavailable) => { control.disabled = Boolean(control.dataset.busy) || unavailable; };
  let locale, actionFailed = false, demoPhase = "demoReady", steamVrPending = false;
  const language = $("language");
  const languageKey = "mocap.setup.language";
  let savedLanguage;
  try { savedLanguage = window.localStorage.getItem(languageKey); } catch {}
  const browserLanguages = (navigator.languages ?? [navigator.language])
    .map(tag => tag?.toLowerCase().split("-")[0])
    .map(code => code === "zh" ? "zh-CN" : code);
  language.value = [savedLanguage, ...browserLanguages].find(code => Object.hasOwn(copy, code)) ?? "en";
  function applyLanguage() {
    const previousLocale = locale;
    locale = copy[language.value];
    document.documentElement.lang = language.value;
    document.title = locale.title;
    for (const id of ["skip-preview", "demo-calibrate", "preview-details-label", "settings-label",
      "privacy-label", "emergency", "hand-model-label", "hand-model-download", "avatar-waiting"]) set(id, locale[id]);
    if (!previousLocale || $("avatar-status").textContent === previousLocale["avatar-status"])
      set("avatar-status", locale["avatar-status"]);
    for (const id of ["language", "next-action", "camera-chips", "preview", "preview-canvas"])
      $(id).setAttribute("aria-label", locale[id]);
    for (const id of ["settings-label", "privacy-label"]) $(id).setAttribute("lang", language.value);
    $("output-controls").setAttribute("aria-label", locale.trackingCaption);
  }
  applyLanguage();
  language.addEventListener("change", () => {
    try { window.localStorage.setItem(languageKey, language.value); } catch {}
    applyLanguage();
    if (state.status) renderCameraChips(list(state.status.cameras));
    renderGuidance();
    preview.updateSummary();
  });
  const button = (caption, callback, danger = false) => {
    const result = node("button", caption, danger ? "danger" : ""); result.type = "button";
    result.addEventListener("click", () => action(result, callback)); return result;
  };
  function message(value, error = false) {
    set("action-message", value); $("action-message").classList.toggle("error", error);
    actionFailed = error;
    renderGuidance();
  }
  async function response(path, method = "GET", body, signal, svg = false, binary = false) {
    if (!path.startsWith("/api/admin/")) throw new Error("管理APIのパスが不正です。");
    const payload = binary ? body : body === undefined ? undefined : JSON.stringify(body);
    if (!binary && payload !== undefined && new TextEncoder().encode(payload).length > 8192) throw new Error("JSON本文は8 KiB以下にしてください。");
    let result;
    try {
      result = await fetch(path, { method, headers: { "X-Mocap-Admin": "1", "Accept": binary ? "application/octet-stream" : svg ? "image/svg+xml" : "application/json", "Content-Type": binary ? "application/octet-stream" : "application/json" },
        body: payload, mode: "same-origin", credentials: "same-origin", redirect: "error", cache: "no-store", referrerPolicy: "no-referrer",
        signal: signal ? AbortSignal.any([signal, AbortSignal.timeout(binary ? 60000 : 5000)]) : AbortSignal.timeout(binary ? 60000 : 5000) });
    } catch (error) {
      if (signal?.aborted) throw error;
      throw new Error("このPCの管理サーバーへ接続できません。");
    }
    if (!result.ok) {
      const detail = await result.json().catch(() => null);
      const error = new Error(typeof detail?.message === "string" ? detail.message : `管理APIエラー (${result.status})`);
      error.status = result.status; error.reason = detail?.reason || detail?.error; throw error;
    }
    return result;
  }
  async function request(path, method = "GET", body, signal) {
    const result = await response(path, method, body, signal);
    if (result.status === 204) return null;
    const bodyText = await result.text();
    if (!bodyText.trim()) return null;
    try { return JSON.parse(bodyText); } catch { throw new Error("管理APIのJSON応答を読み取れません。"); }
  }
  async function svgBlob(path, signal) {
    const result = await response(path, "GET", undefined, signal, true);
    if (result.headers.get("Content-Type")?.split(";")[0].trim() !== "image/svg+xml") throw new Error("SVG応答の形式が不正です。");
    return result.blob();
  }
  async function binaryRequest(path, method = "GET", body, signal) {
    if (path !== "/api/admin/avatar" || !["GET", "PUT"].includes(method)) throw new Error("VRM APIのパスが不正です。");
    if (method === "PUT" && (!body || body.size > 128 * 1024 * 1024)) throw new Error("VRMは128 MiB以下にしてください。");
    const result = await response(path, method, body, signal, false, true);
    return method === "GET" ? result.arrayBuffer() : null;
  }
  async function action(control, callback) {
    if (control.disabled || control.dataset.busy) return;
    control.dataset.busy = "1"; control.disabled = true;
    const errorHost = control.closest?.("article, form, section") ?? control.parent;
    if (errorHost?.actionError) errorHost.actionError.textContent = "";
    // An older poll must not overwrite the outcome of a mutation.
    state.poll?.abort();
    try { const result = await callback(); message(typeof result === "string" ? result : "操作を受け付けました。"); }
    catch (error) {
      message(error.message, true);
      const host = control.closest?.("article, form, section") ?? control.parent;
      if (host) {
        let local = host.actionError;
        if (!local) { local = node("p", undefined, "error"); local.setAttribute("role", "alert"); host.append(local); host.actionError = local; }
        local.textContent = error.message;
      }
    }
    finally {
      delete control.dataset.busy; control.disabled = false;
      if (state.status) { updateControls(); renderCalibration(list(state.status.cameras)); updateUsb(); }
      state.refreshRequested = true; state.poll?.abort(); schedulePoll(0);
    }
  }
  const bind = (id, callback) => $(id).addEventListener("click", () => action($(id), callback));
  const form = (id, callback) => $(id).addEventListener("submit", event => {
    event.preventDefault(); const submit = $(id).querySelector("button[type=submit]");
    return action(submit, () => callback(Object.fromEntries(new FormData($(id)))));
  });

  const preview = createPreview({ document, window, request, binaryRequest, avatarFilePrompt: () => locale["avatar-status"],
    setTimer: setTimeout, clearTimer: clearTimeout, now: () => performance.now() });
  function route(focus = false) {
    const hash = window.location.hash.slice(1);
    const requested = hash === "step-heading" ? state.currentStep : hash;
    state.currentStep = [...steps, ...optionalSteps, "preview"].includes(requested) ? requested : "preview";
    const index = steps.indexOf(state.currentStep), optional = optionalSteps.indexOf(state.currentStep);
    [...steps, ...optionalSteps, "preview"].forEach(step => {
      $(step).hidden = step !== "preview" && step !== state.currentStep;
      if (step === state.currentStep) $("nav-" + step).setAttribute("aria-current", "step");
      else $("nav-" + step).removeAttribute("aria-current");
    });
    if (optional > 0) $("optional-board").open = true;
    if (state.currentStep !== "preview") $("settings").open = true;
    set("step-heading", state.currentStep === "preview" ? "3Dプレビュー" : index >= 0 ? `${["①", "②", "③"][index]} ${titles[index]}` : optionalTitles[optional]);
    preview.setVisible(true);
    renderGuidance();
    $("step-back").hidden = index === 0; $("step-back").href = "#" + steps[Math.max(0, index - 1)];
    $("step-next").hidden = index < 0 || index === steps.length - 1; $("step-next").href = "#" + steps[Math.min(index + 1, steps.length - 1)];
    set("step-next", "次へ: " + titles[Math.min(index + 1, titles.length - 1)]);
    if (focus) $("step-heading").focus();
  }
  window.addEventListener("hashchange", () => route(true)); route();
  $("next-action-link").addEventListener("click", () => {
    const target = $("next-action-link").href.split("#")[1];
    if (target !== "preview") $("settings").open = true;
    else $("preview-details").open = true;
  });

  function renderGuidance() {
    const status = state.reachable ? state.status : null, action = nextAction(status, state.pairing);
    if (status && list(state.pairing?.pending).length) action.step = "cameras";
    // The dashboard carries one short status; full guidance stays in setup.
    const guidance = actionFailed ? "actionError"
      : !status ? (state.status || state.connectionChecked ? "disconnected" : "connecting")
      : status.output_enabled === false ? "stopped"
      : list(state.pairing?.pending).length ? "pairing"
      : action.step === "cameras" ? (list(status.cameras).length ? "checkCamera" : "addCamera")
      : action.step === "vr-calibration" ? "calibrate"
      : action.step === "preview" ? "motion"
      : status.vmc?.sending || status.osc?.sending || status.steamvr?.sending ? "tracking" : "checkOutput";
    const caption = ["cameras", "vr-calibration"].includes(action.step) ? action.step
      : action.step === "preview" ? "showPreview" : "trackingCaption";
    const demo = state.status?.demo === true;
    $("demo-calibrate").hidden = !demo;
    $("next-action-link").hidden = demo;
    const nextMessage = locale[demo ? demoPhase : guidance];
    if ($("next-message").textContent !== nextMessage) set("next-message", nextMessage);
    set("next-action-link", locale[caption]); $("next-action-link").href = "#" + action.step;
    const details = stepDetails(status, state.pairing);
    set("step-reason", state.currentStep === "preview" ? (bodyCalibrated(status) ? "身体基準で追跡中。" : "VRなしでも2Dを確認できます。") : state.currentStep === "vr-calibration" && state.bodyMode ? bodyCalibrationInstruction(status?.body_calibration) : details[state.currentStep].reason);
    for (const [step, detail] of Object.entries(details)) {
      set("badge-" + step, detail.badge);
      $("badge-" + step).className = "badge " + (detail.badge === "完了" ? "ok" : detail.badge === "要対応" ? "warn" : "neutral");
    }
  }

  // Keep action controls and rows stable during the one-second status refresh.
  const views = new Map();
  function keyed(id, entries, make, update) {
    let view = views.get(id);
    if (!view) { const empty = node("p", "該当するデータはありません。"); $(id).replaceChildren(empty); view = { rows: new Map(), empty }; views.set(id, view); }
    const keys = new Set();
    for (const item of entries) {
      const key = String(item.key ?? item.pending_id ?? item.device_id); keys.add(key);
      let row = view.rows.get(key);
      if (!row) { row = make(item); view.rows.set(key, row); $(id).append(row.root); }
      update(row, item);
    }
    for (const [key, row] of view.rows) if (!keys.has(key)) { row.root.remove(); view.rows.delete(key); }
    view.empty.hidden = entries.length > 0;
  }
  const tables = new Map();
  function table(id, headers, entries, values, actions) {
    let view = tables.get(id);
    if (!view) {
      const root = node("table"), head = node("thead"), tr = node("tr"), body = node("tbody");
      for (const caption of headers) { const th = node("th", caption); th.scope = "col"; tr.append(th); }
      head.append(tr); root.append(head, body);
      const scroll = node("div", undefined, "table-scroll"); scroll.tabIndex = 0; scroll.setAttribute("aria-label", headers[0] + "の一覧"); scroll.append(root);
      const empty = node("p", "該当するデータはありません。"); $(id).replaceChildren(scroll, empty);
      view = { body, scroll, empty, rows: new Map() }; tables.set(id, view);
    }
    const keys = new Set();
    for (const [key, item] of entries) {
      keys.add(key); let row = view.rows.get(key);
      if (!row) {
        const tr = node("tr"), cells = values(item).map(() => node("td")); tr.append(...cells);
        if (actions) { const td = node("td"); td.append(actions(item)); tr.append(td); }
        row = { tr, cells }; view.rows.set(key, row); view.body.append(tr);
      }
      values(item).forEach((value, i) => { row.cells[i].textContent = value; });
    }
    for (const [key, row] of view.rows) if (!keys.has(key)) { row.tr.remove(); view.rows.delete(key); }
    view.scroll.hidden = entries.length === 0; view.empty.hidden = entries.length !== 0;
  }

  function renderCalibration(cameras) {
    keyed("calibration-cards", cameras, camera => {
      const root = node("article", undefined, "device-card"), heading = node("h4"), quality = node("p"), progress = node("p"), guidance = node("p", undefined, "guidance"), grid = node("div"), result = node("p"), controls = node("div", undefined, "actions");
      const stepper = node("ol", undefined, "calibration-stepper");
      const stages = ["①ボードをかざす", "②床に置く", "③完了"].map(caption => node("li", caption)); stepper.append(...stages);
      const details = node("details"); details.append(node("summary", "詳細な数値"), quality, progress);
      guidance.setAttribute("role", "status"); result.setAttribute("aria-live", "polite");
      grid.setAttribute("aria-label", "ボード観測の網羅範囲。緑のマスは観測済み");
      const call = suffix => request(`/api/admin/calibration/${encoded(camera.key)}/session/${suffix}`, "POST", suffix === "start" ? {} : undefined);
      const start = button("校正を開始", async () => { await call("start"); result.textContent = "収集を開始しました。"; });
      const intrinsic = button("内部校正だけ保存（VR校正に使う）", async () => {
        await call("intrinsic/finish"); result.textContent = "レンズの内部校正を保存しました。VRで校正するときに使用します。";
        return result.textContent;
      });
      const world = button("床に置いて次へ", () => call("world"));
      const floor = button("このカメラの床ボードを使う", async () => {
        await request("/api/admin/floor/board", "POST", { key: String(camera.key) });
        result.textContent = "保存済みの床ボードで床の高さを設定しました。"; return result.textContent;
      });
      const finish = button("完了", async () => {
        try {
          const value = await call("finish");
          quality.textContent = `再投影 中央値: ${number(value?.quality?.reproj_median_px, "px")} / p95: ${number(value?.quality?.reproj_p95_px, "px")}`;
          result.textContent = "校正を保存しました。次はVR整列を確認してください。";
          return result.textContent;
        } catch (error) { result.textContent = "失敗: " + error.message + "。ボードの実寸と固定位置を確認し、案内に沿って観測を追加するか校正を開始し直してください。"; throw error; }
      });
      const cancel = button("キャンセル", async () => { await call("cancel"); result.textContent = "収集をキャンセルしました。"; });
      const floorHelp = node("p", "内部校正は床置き不要。床ボードは校正を保存し、VR校正を採用した後に使えます。");
      details.append(floorHelp);
      controls.append(start, intrinsic, world, finish, cancel, floor); root.append(heading, stepper, grid, guidance, controls, result, details);
      const row = { root, heading, stages, quality, progress, guidance, grid, start, intrinsic, world, finish, cancel, floor, result, gridVersion: null };
      return row;
    }, (row, camera) => {
      const calibration = camera.calibration ?? {}, session = calibration.session;
      row.heading.textContent = `${text(camera.label)} (${text(camera.key)}) · ${label(camera.state)}`;
      row.quality.textContent = `校正: ${label(calibration.state)} / 再投影 中央値: ${number(calibration.reproj_median_px, "px")} / p95: ${number(calibration.reproj_p95_px, "px")}`;
      row.progress.textContent = session ? `段階: ${label(session.stage)} / 推定用: ${number(session.fit_views, "枚", 0)} / 検証用: ${number(session.validation_views, "枚", 0)} / 網羅率: ${number(typeof session.coverage === "number" ? session.coverage * 100 : null, "%")} / 傾きの広がり: ${number(session.tilt_spread_deg, "°")} / 床観測: ${number(session.world_views, "枚", 0)}` : "未収集中";
      row.guidance.textContent = session?.error ? "失敗: " + text(session.error) + "。ボードの実寸と固定位置を確認して、校正を開始し直してください。" : session ? hint(session.hint) : calibration.state === "valid" ? "校正済みです。設置位置を変えた場合はやり直してください。" : "開始ボタンから校正できます。";
      const stage = calibration.state === "valid" || session?.stage === "done" ? 2 : session?.stage === "world" || session?.stage === "fitting" ? 1 : 0;
      row.stages.forEach((item, i) => { item.className = i === stage ? "current" : ""; if (i === stage) item.setAttribute("aria-current", "step"); else item.removeAttribute("aria-current"); });
      [row.start, row.world, row.finish].forEach((control, i) => { control.className = (i === 0 && (!session || ["done", "failed"].includes(session.stage)) || i === 1 && session?.stage === "intrinsics" || i === 2 && session?.stage === "world") ? "primary" : "secondary"; });
      const geometry = coverageCells(session?.coverage_grid), version = JSON.stringify(geometry);
      if (row.gridVersion !== version) {
        row.gridVersion = version; row.grid.replaceChildren();
        if (geometry) {
          row.grid.className = `coverage-grid cols-${geometry.cols}`;
          row.grid.append(...geometry.cells.map((covered, i) => {
            const cell = node("span", covered ? "✓" : "·", covered ? "covered" : "uncovered");
            cell.setAttribute("aria-label", `${i + 1}: ${covered ? "観測済み" : "未観測"}`); return cell;
          }));
        }
      }
      row.grid.hidden = !geometry;
      const collecting = Boolean(session && !["done", "failed"].includes(session.stage));
      disable(row.start, collecting || ["Disconnected", "Rejected"].includes(camera.state));
      disable(row.world, !session?.ready || session.stage !== "intrinsics");
      disable(row.intrinsic, !session?.ready || session.stage !== "intrinsics");
      disable(row.floor, state.status?.vr_calibration?.phase !== "accepted" || calibration.state !== "valid" || collecting);
      disable(row.finish, !session?.ready || session.stage !== "world");
      disable(row.cancel, !session);
    });
  }
  let choiceMade = false, heightLoaded = false;
  function chooseBody(value) {
    choiceMade = true; state.bodyMode = value; $("body-calibration-panel").hidden = !value; $("vr-calibration-panel").hidden = value;
    $("choose-body").setAttribute("aria-pressed", String(value)); $("choose-vr").setAttribute("aria-pressed", String(!value));
  }
  bind("choose-body", () => chooseBody(true)); bind("choose-vr", () => chooseBody(false));
  bind("body-start", () => request("/api/admin/body-calibration/start", "POST", bodyHeightPayload($("body-height").value)));
  bind("body-finish", () => request("/api/admin/body-calibration/finish", "POST"));
  bind("body-accept", () => request("/api/admin/body-calibration/accept", "POST"));
  bind("body-cancel", () => request("/api/admin/body-calibration/cancel", "POST"));
  function renderBodyCalibration(status) {
    const session = status.body_calibration ?? {}, phase = session.phase ?? "idle", result = session.result;
    if (!heightLoaded) { const height = status.body_height_m ?? session.height_m; if (Number.isFinite(height)) $("body-height").value = String(height * 100); heightLoaded = true; }
    if (!choiceMade && (phase !== "idle" || bodyCalibrated(status))) chooseBody(true);
    const phases = {idle:"未着手",collecting:"観測を収集中",solving:"計算中",done:"検証結果を確認",failed:"不合格",cancelled:"キャンセル済み",accepted:"採用済み"};
    set("body-calibration-state", "校正状態: " + (phases[phase] ?? "確認中") + " / " + number(session.elapsed_s,"秒"));
    set("body-calibration-hint", bodyCalibrationInstruction(session));
    keyed("body-calibration-cameras", list(session.progress), () => {
      const root = node("article", undefined, "device-card"), heading = node("h4"), advice = node("p"), counts = node("p");
      const details = node("details"); details.append(node("summary", "収集の数値"), counts);
      root.append(heading, advice, details); return {root,heading,advice,counts};
    }, (row,camera) => {
      row.heading.textContent = list(status.cameras).find(c => c.key === camera.key)?.label ?? text(camera.label);
      row.advice.textContent = phase === "collecting" && session.elapsed_s < 3 ? "3秒まっすぐ立ってください。" : bodyCalibrationHint(camera.hint);
      row.counts.textContent = `有効な観測: ${number(camera.usable_frames,"回",0)} / 収集: ${number(camera.frames,"回",0)} / 観測時間: ${number(camera.duration_s,"秒")} / 画面内の範囲: ${number(camera.coverage_percent,"%")}`;
    });
    set("body-calibration-result", result ? (result.passed ? vrConfidence(result.confidence) : "検証に不合格。採用できません。") : "");
    const errors = list(result?.failed_gates).map(bodyCalibrationError);
    if (session.error) errors.push(bodyCalibrationError(session.error));
    $("body-calibration-errors").replaceChildren(...[...new Set(errors)].map(value => node("p",value,"error")));
    $("body-calibration-quality").replaceChildren(...list(result?.cameras).map(c => node("p", `${text(c.key)} / 検証再投影 中央値: ${number(c.holdout_median_px,"px")} / p95: ${number(c.holdout_p95_px,"px")}`)));
    const busy = ["collecting","solving"].includes(phase);
    disable($("body-start"), busy || ["collecting","solving","review"].includes(status.vr_calibration?.phase) || list(status.cameras).filter(c => !["Disconnected","Rejected","Suspended"].includes(c.state)).length < 1);
    disable($("body-finish"), phase !== "collecting");
    disable($("body-accept"), phase !== "done" || result?.passed !== true);
    disable($("body-cancel"), !["collecting","solving","done","failed"].includes(phase));
    $("body-height").disabled = busy;
    const candidates = list(status.cameras).filter(c => !["Disconnected","Rejected","Suspended"].includes(c.state) && !(c.calibration?.state === "valid" && c.calibration?.world === "body_floor"));
    const canAdd = list(status.cameras).some(c => c.calibration?.state === "valid" && c.calibration?.world === "body_floor");
    $("body-add-controls").hidden = !canAdd || !candidates.length;
    const selected = $("body-add-camera").value;
    $("body-add-camera").replaceChildren(...candidates.map(c => { const option = node("option", c.label || c.key); option.value = c.key; return option; }));
    $("body-add-camera").value = candidates.some(c => c.key === selected) ? selected : candidates[0]?.key ?? "";
    disable($("body-add-start"), busy || !canAdd || !candidates.length || ["collecting","solving","review"].includes(status.vr_calibration?.phase));
  }
  function renderVrCalibration(status) {
    const session = status.vr_calibration ?? {}, phase = session.phase ?? "idle", result = session.result;
    const steamVr = status.steamvr?.enabled === true;
    const phases = { idle: "未着手", collecting: "観測を収集中", solving: "計算中", review: "検証結果を確認", accepted: "採用済み", failed: "失敗" };
    set("vr-calibration-state", "校正状態: " + (phases[phase] ?? "確認中"));
    $("vr-calibration-state").className = "chip " + (phase === "accepted" ? "ok" : phase === "failed" ? "bad" : "neutral");
    set("vr-calibration-hint", vrCalibrationInstruction(status));
    $("vr-calibration-solving").hidden = phase !== "solving";
    const progress = list(session.progress);
    keyed("vr-calibration-cameras", progress, () => {
      const root = node("article", undefined, "device-card"), heading = node("h4"), advice = node("p", undefined, "guidance"), counts = node("p");
      const details = node("details"); details.append(node("summary", "収集の数値"), counts);
      root.append(heading, advice, details); return { root, heading, advice, counts };
    }, (row, camera) => {
      row.heading.textContent = `${text(camera.label)} (${text(camera.key)})`;
      row.advice.textContent = hint(camera.hint, steamVr);
      row.counts.textContent = `頭: ${number(camera.samples?.[0], "回", 0)} / 左手首: ${number(camera.samples?.[1], "回", 0)} / 右手首: ${number(camera.samples?.[2], "回", 0)} / 観測時間: ${number(camera.duration_s, "秒")} / 画面内の範囲: ${number(camera.occupied_cells, "マス", 0)} / 面積率: ${number(typeof camera.hull_fraction === "number" ? camera.hull_fraction * 100 : null, "%")}`;
    });
    set("vr-calibration-result", result ? result.passed === true ? "検証に合格。採用前に信頼性を確認してください。" : "検証に不合格。採用できません。" : "");
    if (phase === "accepted") set("vr-calibration-result", "採用済み。床とVR空間を確認してください。");
    $("vr-calibration-confidence").hidden = !result;
    set("vr-calibration-confidence", result ? vrConfidence(result.confidence) : "");
    $("vr-calibration-confidence").className = "chip " + (result?.confidence === "IndependentMultiCamera" ? "neutral" : "warn");
    const errors = [];
    if (session.error) errors.push(vrCalibrationError(session.error, steamVr));
    for (const failure of list(result?.failed_gates)) {
      const camera = list(status.cameras).find(c => String(c.key) === String(failure.key));
      errors.push((camera ? `${text(camera.label)}: ` : "") + vrCalibrationError(failure.gate, steamVr));
    }
    $("vr-calibration-errors").replaceChildren(...[...new Set(errors)].map(value => node("p", value, "error")));
    $("vr-calibration-quality").replaceChildren(...list(result?.cameras).map(camera => {
      const name = list(status.cameras).find(c => String(c.key) === String(camera.key))?.label ?? camera.key;
      return node("p", `${text(name)} / 検証再投影 中央値: ${number(camera.holdout_median_px, "px")} / p95: ${number(camera.holdout_p95_px, "px")}`);
    }));
    set("vr-floor-state", "床: " + floorStatus(status.floor));
    set("vr-space-state", "VR空間: " + (["need_camera","need_two_cameras"].includes(status.vr_space?.reason) ? "確認には校正済みカメラが必要です。"
      : status.vr_space?.state === "confirmed" ? "確認済み。VR空間を変更したら再校正してください。"
      : status.vr_space?.state === "recalibration_required" ? "空間が変化。出力を停止し、再校正が必要です。"
      : "保存済みの校正との一致を確認中です。"));
    $("vr-space-state").className = status.vr_space?.state === "recalibration_required" ? "error" : "";
  }
  function renderSteamVr(steamVr) {
    const enabled = steamVr?.enabled === true;
    if (!steamVrPending) $("steamvr-enabled").checked = enabled;
    const stateLabel = steamVrStatus(steamVr);
    if ($("steamvr-state").textContent !== stateLabel) set("steamvr-state", stateLabel);
    $("steamvr-state").className = "chip " + (steamVr?.sending ? "ok" : steamVr?.disabled_reason === "space_mismatch" ? "bad" : enabled ? "warn" : "neutral");
    const error = steamVrError(steamVr?.last_error);
    if ($("steamvr-error").textContent !== error) set("steamvr-error", error);
    $("steamvr-error").hidden = !error;
    set("steamvr-echo", `エコー誤差: ${number(steamVr?.echo_error_mm, "mm")}`);
    $("steamvr-fbt-hint").hidden = !enabled;
    $("osc-fbt-hint").hidden = enabled;
    set("vr-calibration-prerequisite", enabled
      ? "周囲の安全を確保。SteamVRでHMDと両コントローラーの追跡を確認する。"
      : "周囲の安全を確保。VRChatの頭・両手首OSCを有効にする。");
  }
  function renderCameraChips(cameras) {
    keyed("camera-chips", cameras, camera => {
      const root = node("a", undefined, "camera-chip"), dot = node("span", "", "camera-dot"), name = node("span");
      const statusLabel = node("span");
      root.href = "#cameras"; dot.setAttribute("aria-hidden", "true"); name.dataset.cameraName = "1";
      root.addEventListener("click", () => { $("settings").open = true; });
      root.append(dot, name, statusLabel); return { root, dot, name, statusLabel };
    }, (row, camera) => {
      const active = ["Active", "Contributing", "Ramping"].includes(camera.state);
      row.name.textContent = text(camera.label);
      const tone = active ? "ok" : ["Disconnected", "Rejected", "Suspended"].includes(camera.state) ? "bad" : "warn";
      row.dot.className = "camera-dot " + tone;
      row.statusLabel.textContent = locale.cameraState[tone];
      row.root.title = `${label(camera.state)} · ${number(camera.capture_fps, "fps")} · ${number(camera.freshness_ms, "ms")}`;
      row.root.setAttribute("aria-label", `${row.name.textContent}: ${row.statusLabel.textContent}`);
    });
    const { empty } = views.get("camera-chips");
    if (cameras.length === 0) {
      const message = locale.noCamera + " ";
      const caption = locale.addCamera;
      if (empty.textContent !== message + caption) {
        const link = node("a", caption);
        link.href = "#cameras";
        link.addEventListener("click", () => { $("settings").open = true; });
        empty.textContent = message;
        empty.append(link);
      }
    }
  }
  function renderStatus(status) {
    for (const row of state.usbRows) { row.started = false; row.stopped = false; }
    const cameras = list(status.cameras), vr = status.vr_input ?? {}, osc = status.osc ?? {}, fusion = status.fusion ?? {}, alignment = status.alignment ?? {};
    renderCameraChips(cameras);
    $("hand-model-chip").hidden = status.demo === true
      || (status.setup?.auto_download_models === false && cameras.length === 0)
      || !["missing", "download_failed"].includes(status.setup?.hand_model);
    set("output-state", status.output_enabled === true ? "出力: 有効" : status.output_enabled === false ? "出力: 停止中" : "出力: —");
    $("output-state").className = "chip " + ((osc.sending || status.vmc?.sending) && status.output_enabled ? "ok" : "warn");
    set("pwa-url", "スマホで開くページ: " + text(status.link?.pwa_url?.split("#")[0]));
    set("link-state", `スマホ接続のシグナリング: ${label(status.link?.signaling)} / ルーム参加: ${flag(status.link?.room_joined)}`);
    set("usb-readiness", "USB推論の準備: " + label(status.setup?.usb_inference));
    const setup = status.setup ?? {}, downloading = setup.usb_inference === "downloading";
    $("usb-setup").hidden = !["runtime_missing", "model_missing", "downloading", "download_failed", "error"].includes(setup.usb_inference);
    $("usb-download-progress").hidden = !downloading;
    const usbProgress = downloadProgress(setup.download);
    if (downloading && usbProgress.fraction !== null) $("usb-download-progress").value = usbProgress.fraction;
    else $("usb-download-progress").removeAttribute("value");
    set("usb-download-message", downloading ? usbProgress.description
      : setup.auto_download_models === false ? "自動取得は無効です。オフラインで配置するか、設定のauto_download_modelsをtrueにして起動してください。"
      : setup.usb_inference === "download_failed" ? `取得に失敗: ${downloadError(setup.download_error)}。接続や保存先を確認して再試行してください。`
      : "不足する推論環境を自動取得します。開始しない場合は再試行してください。");
    $("usb-download-message").classList.toggle("error", setup.usb_inference === "download_failed");
    renderGuidance(); updateUsb();
    const boardVersion = JSON.stringify(status.setup?.board ?? null);
    if (state.boardVersion !== null && state.boardVersion !== boardVersion) clearBoard();
    state.boardVersion = boardVersion;
    if (!state.boardLoaded && status.setup?.board) {
      const board = status.setup.board;
      for (const [id, field] of [["board-id", "board_id"], ["board-x", "squares_x"], ["board-y", "squares_y"], ["board-square", "square_m"], ["board-marker", "marker_m"]]) $(id).value = board[field] ?? "";
      state.boardLoaded = true;
    }
    renderCalibration(cameras); renderVrCalibration(status); renderBodyCalibration(status);
    const selector = $("profile-camera"), keys = cameras.map(c => String(c.key)), previous = selector.value;
    if (JSON.stringify(keys) !== selector.dataset.keys) {
      selector.replaceChildren(...cameras.map(c => { const option = node("option", `${text(c.label)} (${text(c.key)})`); option.value = String(c.key); return option; }));
      if (!keys.length) { const option = node("option", "カメラなし"); option.value = ""; selector.append(option); }
      if (keys.includes(previous)) selector.value = previous;
      selector.dataset.keys = JSON.stringify(keys);
    }
    table("camera-table", ["カメラ", "状態", "最終理由", "校正", "品質監視", "監視誤差 EWMA", "時計 / 不確かさ", "取得 / 推論", "撮影制約", "観測経過", "推論 p95", "寄与重み", "処理モード", "操作"], cameras.map(c => [c.key, c]),
      c => [text(c.label), label(c.state), label(c.last_reason), label(c.calibration?.state), label(c.monitor?.status), number(c.monitor?.ewma_px, "px"), `${label(c.clock?.quality)} / ${number(c.clock?.uncertainty_ms, "ms")}`, `${number(c.capture_fps, "fps")} / ${number(c.inference_fps, "fps")}`, Array.isArray(c.constraints) ? c.constraints.length ? c.constraints.map(label).join(" / ") : "なし" : "—", number(c.freshness_ms, "ms"), number(c.inference_p95_ms, "ms"), number(c.weight, "", 2), label(c.mode)], camera => {
        const controls = node("div", undefined, "actions");
        for (const [suffix, caption] of [["suspend", "一時除外"], ["resume", "復帰"]]) controls.append(button(caption, () => request(`/api/admin/cameras/${encoded(camera.key)}/${suffix}`, "POST")));
        return controls;
      });
    keyed("tracker-table", list(status.trackers).map(t => ({ ...t, key: t.role })), () => {
      const root = node("article", undefined, "tracker-chip"), heading = node("strong"), quality = node("p"), mode = node("p"), age = node("p"); root.append(heading, quality, mode, age); return { root, heading, quality, mode, age };
    }, (row, tracker) => {
      row.root.className = "tracker-chip " + (tracker.quality === "Lost" || tracker.rotation_quality === "Lost" ? "bad" : tracker.quality === "Degraded" || tracker.rotation_quality === "Degraded" ? "warn" : tracker.quality === "Good" && tracker.rotation_quality === "Good" ? "ok" : "neutral");
      row.heading.textContent = label(tracker.role); row.quality.textContent = `位置: ${label(tracker.quality)} / 回転: ${label(tracker.rotation_quality)}`;
      row.mode.textContent = trackingMode(tracker.mode); row.age.textContent = "観測から " + number(tracker.observation_age_ms, "ms");
    });
    $("placement-hints").replaceChildren(...(status.placement?.state === "unavailable" || !status.placement ? [node("p", "配置を判断するための観測がまだありません。", "neutral")] : list(status.placement.hints).length ? list(status.placement.hints).map(value => node("p", placementHint(value), "notice")) : [node("p", "現在、カメラ配置の追加案内はありません。")]));
    set("vr-ages", `VR入力の鮮度 — 頭: ${number(vr.head_age_ms, "ms")} / 左手首: ${number(vr.left_wrist_age_ms, "ms")} / 右手首: ${number(vr.right_wrist_age_ms, "ms")}`);
    set("osc-state", oscStatus(status));
    $("osc-state").className = "chip " + (osc.sending ? "ok" : "neutral");
    set("osc-target", "宛先: " + (osc.target || "自動検出"));
    $("vmc-quick").setAttribute("aria-pressed", String(status.vmc?.enabled === true && status.output_enabled === true));
    set("accuracy-level", accuracyLabel(status.accuracy));
    $("accuracy-regions").replaceChildren(...accuracyRegions(status.accuracy).map(r => node("span", r.text, "avatar-source avatar-source-" + r.source)));
    const vmc = status.vmc;
    set("vmc-state", vmcStatus(vmc));
    $("vmc-state").className = "chip " + (vmc?.sending ? "ok" : "neutral");
    set("vmc-details", `${number(vmc?.rate_hz, "Hz")} / ${number(vmc?.bones_sent, "骨", 0)}`);
    if (vmc && !$("vmc-form").dataset.dirty && !$("vmc-form").querySelector("button[type=submit]")?.dataset.busy) {
      $("vmc-target").value = vmc.target || "127.0.0.1:39539";
      $("vmc-enabled").checked = vmc.enabled === true;
      $("vmc-idle").checked = vmc.idle_unseen === true;
    }
    renderSteamVr(status.steamvr);
    set("osc-details", `OSC宛先: ${text(osc.target)} / 発見: ${flag(osc.discovered)} / OSCQuery広告: ${flag(osc.oscquery_advertised)}`);
    set("fusion-state", `統合ステップ p95: ${number(fusion.step_p95_ms, "ms")} / 寄与カメラ数: ${number(fusion.contributing_cameras, "", 0)}`);
    set("alignment-result", `整列状態: ${label(alignment.state)} / 方法: ${alignment.method === "auto" ? "自動（実験的）" : alignment.method === "contact" ? "接触（基準）" : "—"}${alignment.error ? " / " + text(alignment.error) + "。開始し直すか別の方法を試してください。" : ""}`);
    set("alignment-numbers", `残差RMS: ${number(alignment.residual_rms_mm, "mm")} / 検証誤差: ${number(alignment.validation_error_mm, "mm")}`);
    const progress = alignment.method === "auto" ? alignment.progress : null;
    set("auto-progress", `標本数: ${number(progress?.samples, "", 0)} / 網羅率: ${number(typeof progress?.coverage === "number" ? progress.coverage * 100 : null, "%")}`);
    set("auto-hint", alignment.error ? "失敗: " + text(alignment.error) : progress ? hint(progress.hint) : "開始すると動作の案内が表示されます。");
    renderContact(alignment); updateControls();
  }
  function updateControls() {
    disable($("vmc-quick"), !state.status);
    const steamVr = state.status?.steamvr;
    disable($("osc-toggle"), !state.status || steamVr?.enabled === true);
    $("osc-toggle").setAttribute("aria-pressed", String(steamVr?.enabled !== true && state.status?.osc?.enabled !== false && state.status?.output_enabled === true));
    updateSteamVrControls();
    const setup = state.status?.setup;
    disable($("usb-download-retry"), setup?.auto_download_models !== true
      || !["runtime_missing", "model_missing", "download_failed", "error"].includes(setup?.usb_inference));
    const alignment = state.status?.alignment ?? {}, collecting = alignment.state === "collecting", auto = collecting && alignment.method === "auto", contact = collecting && alignment.method === "contact";
    disable($("auto-start"), collecting); disable($("contact-start"), collecting);
    disable($("auto-finish"), !auto || alignment.progress?.ready !== true);
    disable($("auto-cancel"), alignment.method !== "auto" || !["collecting", "invalid"].includes(alignment.state));
    disable($("alignment-finish"), !contact || (alignment.progress ? alignment.progress.ready !== true : !state.points.length)); disable($("contact-cancel"), alignment.method !== "contact" || !["collecting", "invalid"].includes(alignment.state));
    for (const control of $("sample-points").querySelectorAll("button")) disable(control, !contact);
    const enabled = state.status?.output_enabled;
    set("output-toggle", enabled === true ? "出力を停止" : "出力を有効にする");
    disable($("output-toggle"), typeof enabled !== "boolean");
    const session = state.status?.vr_calibration ?? {}, phase = session.phase ?? "idle";
    const active = ["collecting", "solving"].includes(phase);
    if (state.status) renderBodyCalibration(state.status);
    set("vr-calibration-primary", phase === "collecting" ? "収集を終了して計算" : phase === "solving" ? "校正を計算中…" : phase === "review" && session.result?.passed === true ? "この校正を使う" : phase === "accepted" || restoredVrProfile(state.status) ? "VRで校正をやり直す" : "VRで校正を開始");
    const progress = list(session.progress);
    disable($("vr-calibration-primary"), !state.status || ["collecting","solving","done"].includes(state.status?.body_calibration?.phase) || phase === "solving"
      || !list(state.status?.cameras).some(c => !["Disconnected", "Rejected", "Suspended"].includes(c.state))
      || (phase === "collecting" && (!progress.length || !progress.every(p => p.hint === "Ready"))));
    disable($("vr-calibration-cancel"), !active && phase !== "review" && phase !== "failed");
  }
  function updateSteamVrControls() {
    const steamVr = state.status?.steamvr;
    disable($("steamvr-enabled"), steamVrPending || !steamVr);
    disable($("steamvr-install"), steamVrPending || steamVr?.steamvr_found !== true);
    disable($("steamvr-uninstall"), steamVrPending || !(steamVr?.registered || steamVr?.installed));
  }
  function renderPairing(pairing) {
    keyed("pending", list(pairing.pending), item => {
      const root = node("article", undefined, "device-card"), name = node("h4"), sas = node("p", undefined, "confirmation"), controls = node("div", undefined, "actions");
      const approve = button("両画面のSAS一致を確認・承認", () => request(`/api/admin/pairing/${encoded(item.pending_id)}/approve`, "POST"));
      approve.className = "primary";
      controls.append(approve, button("拒否", () => request(`/api/admin/pairing/${encoded(item.pending_id)}/reject`, "POST"), true)); root.append(name, sas, controls);
      return { root, name, sas, approve };
    }, (row, item) => {
      row.name.textContent = text(item.label); const valid = typeof item.sas === "string" && /^\d{6}$/.test(item.sas);
      row.sas.textContent = "SAS: " + (valid ? item.sas : "—"); disable(row.approve, !valid);
    });
    keyed("devices", list(pairing.devices), item => {
      const root = node("article", undefined, "device-card"), name = node("h4"), connection = node("p");
      root.append(name, connection, button("端末を失効", () => request(`/api/admin/devices/${encoded(item.device_id)}`, "DELETE"), true));
      return { root, name, connection };
    }, (row, item) => { row.name.textContent = `${text(item.label)} / ID: ${text(item.device_id)}`; row.connection.textContent = (item.connected === true ? "接続中" : item.connected === false ? "未接続" : "接続状態不明") + " / " + pathLabel(list(state.status?.privacy?.authenticated_peers).find(peer => String(peer.device_id) === String(item.device_id))?.path); row.connection.className = "chip " + (item.connected === true ? "ok" : "neutral"); });
    renderGuidance(); updateInvite();
  }
  function updateInvite() {
    clearTimeout(state.inviteTimer);
    const pairing = state.pairing, seconds = countdown(pairing?.expires_at_ms, Date.now()), open = pairing?.pairing_open === true && seconds !== null && seconds > 0;
    set("pairing-state", `受付状態: ${open ? `受付中 / 残り${seconds}秒` : pairing ? "閉じています" : "—"}`);
    disable($("pairing-close"), !open);
    if (document.hidden || !open) { clearQr(); if (!open) set("qr-message", "QRは受付中のみ表示します。"); return; }
    const key = String(pairing.expires_at_ms);
    if (state.qrKey !== key) {
      clearQr(); state.qrKey = key; set("qr-message", "QRを取得中…"); void loadQr(key, pairing.expires_at_ms);
    }
    // Expire the image even while a status request is waiting or timing out.
    state.inviteTimer = setTimeout(updateInvite, Math.min(1000, Math.max(0, pairing.expires_at_ms - Date.now())));
  }
  function clearQr() {
    clearTimeout(state.inviteTimer);
    state.qrRequest?.abort(); state.qrRequest = null; $("qr-area").hidden = true; $("pairing-qr").removeAttribute("src");
    if (state.qrUrl) URL.revokeObjectURL(state.qrUrl);
    state.qrUrl = null; state.qrKey = null;
  }
  async function loadQr(key, expiresAt) {
    const controller = new AbortController(); state.qrRequest = controller;
    try {
      const blob = await svgBlob("/api/admin/pairing/qr.svg", controller.signal);
      if (controller.signal.aborted || document.hidden || state.qrRequest !== controller || state.qrKey !== key || countdown(expiresAt, Date.now()) === 0) return;
      state.qrUrl = URL.createObjectURL(blob); $("pairing-qr").src = state.qrUrl;
    } catch (error) {
      if (!controller.signal.aborted && state.qrRequest === controller) {
        clearQr(); state.qrKey = key; set("qr-message", "QRを取得できません。招待を開き直してください。 " + error.message);
      }
    } finally { if (state.qrRequest === controller) state.qrRequest = null; }
  }
  $("pairing-qr").addEventListener("load", () => {
    if (!state.qrKey || !state.qrUrl || $("pairing-qr").src !== state.qrUrl || document.hidden) return;
    $("qr-area").hidden = false; set("qr-message", "スマホでQRを読み取ってください。");
  });
  $("pairing-qr").addEventListener("error", () => {
    const key = state.qrKey; clearQr(); state.qrKey = key; set("qr-message", "QR画像を表示できません。招待を開き直してください。");
  });
  function clearBoard() {
    state.boardRequest?.abort(); state.boardRequest = null;
    $("board-print").hidden = true; $("board-print").removeAttribute("href");
    if (state.boardUrl) URL.revokeObjectURL(state.boardUrl); state.boardUrl = null;
  }
  bind("board-download", async () => {
    clearBoard(); const controller = new AbortController(); state.boardRequest = controller;
    try {
      const blob = await svgBlob("/api/admin/calibration/board.svg", controller.signal);
      if (controller.signal.aborted || document.hidden || state.boardRequest !== controller) return;
      state.boardUrl = URL.createObjectURL(blob); $("board-print").href = state.boardUrl; $("board-print").hidden = false;
      return "印刷用SVGを取得しました。ダウンロードして100 %で印刷してください。";
    } finally { if (state.boardRequest === controller) state.boardRequest = null; }
  });
  async function loadUsb() {
    try {
      const devices = await request("/api/admin/usb/devices");
      if (!Array.isArray(devices)) throw new Error("USB一覧の応答形式が不正です。");
      state.usbRows = [];
      $("usb-devices").replaceChildren(...devices.map(device => {
        const card = node("article", undefined, "device-card"), picker = node("select"), modes = list(device.modes), result = node("p", "確定モード: 未確認"), capturing = node("p", undefined, "chip neutral"), guidance = node("p"), enableLink = node("a", "出力の停止を解除する");
        enableLink.href = "#tracking";
        picker.setAttribute("aria-label", `${text(device.label)}の取得モード`);
        picker.append(...modes.map((mode, i) => { const option = node("option", usbMode(mode)); option.value = String(i); return option; }));
        picker.value = String(defaultModeIndex(modes));
        const start = button("取得開始", async () => {
          const mode = modes[Number(picker.value)]; if (!mode) throw new Error("対応モードを選択してください。");
          const actual = await request(`/api/admin/usb/${encoded(device.index)}/start`, "POST", { width: mode.width, height: mode.height, fps: mode.fps });
          result.textContent = "確定モード: " + usbMode(actual); row.started = true; row.stopped = false;
        }); start.disabled = !modes.length;
        start.className = "primary";
        const stop = button("取得停止・解放", async () => { await request(`/api/admin/usb/${encoded(device.index)}/stop`, "POST"); row.started = false; row.stopped = true; result.textContent = "確定モード: 未確認"; });
        const controls = node("div", undefined, "actions"); controls.append(start, stop);
        const row = { index: device.index, modes, picker, start, stop, capturing, guidance, enableLink, started: false, stopped: false }; state.usbRows.push(row);
        card.append(node("h4", `${text(device.label)} / USB ${text(device.index)}`), capturing, guidance, enableLink, picker, controls, result); return card;
      }));
      updateUsb();
      set("usb-message", devices.length ? "対応モードを選んで取得を開始してください。" : "USBカメラはありません。");
    } catch (error) { set("usb-message", error.message); throw error; }
  }
  function updateUsb() {
    for (const row of state.usbRows) {
      const camera = list(state.status?.cameras).find(c => c.source === "usb" && c.index === row.index);
      const capturing = !row.stopped && (row.started || Boolean(camera && !["Disconnected", "Rejected", "Discovered"].includes(camera.state)));
      row.capturing.textContent = `${capturing ? "撮影中" : "撮影停止中"} / ${label(camera?.state)}`;
      row.capturing.className = "chip " + (capturing ? "ok" : "neutral");
      row.guidance.textContent = capturing ? "停止するには「取得停止・解放」を押してください。" : state.status?.output_enabled === false ? "出力停止中は撮影できません。停止を解除してください。" : state.status?.setup?.usb_inference !== "ready" ? "USBの準備完了を待ってください。" : !row.modes.length ? "利用できる取得モードがありません。" : "取得モードを選んで開始してください。";
      row.enableLink.hidden = state.status?.output_enabled !== false;
      disable(row.start, capturing || !row.modes.length || state.status?.setup?.usb_inference !== "ready" || state.status?.output_enabled !== true);
      disable(row.stop, !capturing); disable(row.picker, capturing);
    }
  }

  function renderContact(alignment) {
    const points = contactPoints(alignment, state.points);
    $("contact-reload").hidden = alignment.method !== "contact" || Array.isArray(alignment.progress?.points);
    keyed("sample-points", points.map(point => ({ ...point, key: point.id })), point => {
      const root = node("article", undefined, "device-card"), heading = node("h4"), counts = node("p"), controls = node("div", undefined, "actions"), records = {};
      for (const [hand, caption] of [["left", "左手"], ["right", "右手"]]) {
        const record = button(`${caption}: 標本を記録 (0)`, async () => {
          await request("/api/admin/alignment/sample", "POST", { point_id: point.id, hand });
          const local = state.points.find(p => p.id === point.id);
          if (local) { const key = "samples_" + hand; local[key] = (local[key] ?? 0) + 1; record.textContent = `${caption}: 標本を記録 (${local[key]})`; }
        }); records[hand] = record; controls.append(record);
      }
      root.append(heading, counts, controls); return { root, heading, counts, records };
    }, (row, point) => {
      row.heading.textContent = `${text(point.id)} / ${point.validation ? "検証点（計算に使わず確認）" : "対応点"} / ${list(point.board_xyz_m).map(v => number(v, "", 3)).join(", ")} m`;
      row.root.className = "device-card" + (point.validation ? " validation-point" : "");
      row.counts.textContent = `記録数 — 左手: ${number(point.samples_left, "回", 0)} / 右手: ${number(point.samples_right, "回", 0)}`;
      for (const [hand, caption] of [["left", "左手"], ["right", "右手"]]) row.records[hand].textContent = `${caption}: 標本を記録 (${number(point["samples_" + hand], "", 0)})`;
    });
  }
  bind("emergency", () => request("/api/admin/output", "POST", { enabled: false }));
  bind("hand-model-download", () => request("/api/admin/setup/download", "POST"));
  bind("vmc-quick", async () => {
    const vmc = state.status?.vmc ?? {};
    const enabled = !(vmc.enabled && state.status.output_enabled);
    await request("/api/admin/vmc", "PUT", { enabled, target: vmc.target || "127.0.0.1:39539", idle_unseen: vmc.idle_unseen === true });
    if (enabled && !state.status.output_enabled) await request("/api/admin/output", "POST", { enabled: true });
  });
  bind("output-toggle", () => request("/api/admin/output", "POST", { enabled: !state.status.output_enabled }));
  bind("osc-toggle", () => {
    const enabled = state.status.osc?.enabled === false || !state.status.output_enabled;
    return request("/api/admin/output", "POST", { enabled: enabled || state.status.output_enabled, osc_enabled: enabled });
  });
  bind("body-add-start", () => request("/api/admin/body-calibration/start", "POST", { mode: "add_camera", cameras: [$("body-add-camera").value] }));
  $("vmc-form").addEventListener("input", () => { $("vmc-form").dataset.dirty = "1"; });
  form("vmc-form", async () => {
    await request("/api/admin/vmc", "PUT", { enabled: $("vmc-enabled").checked, target: $("vmc-target").value.trim(), idle_unseen: $("vmc-idle").checked });
    delete $("vmc-form").dataset.dirty;
  });
  async function changeSteamVr(suffix, method, body) {
    steamVrPending = true; updateSteamVrControls();
    try {
      state.status.steamvr = await request(`/api/admin/steamvr${suffix}`, method, body);
    } catch (error) {
      if (error.reason) error.message = steamVrError(error.reason);
      throw error;
    } finally {
      steamVrPending = false;
      renderSteamVr(state.status.steamvr);
    }
  }
  $("steamvr-enabled").addEventListener("change", () => action($("steamvr-enabled"), async () => {
    const enabled = $("steamvr-enabled").checked;
    await changeSteamVr("", "PUT", { enabled });
    return `VR入力を${enabled ? "SteamVR" : "VRChatのOSC"}に切り替えました。VRで再校正してください。`;
  }));
  bind("steamvr-install", () => changeSteamVr("/install", "POST"));
  $("steamvr-uninstall").addEventListener("click", () => {
    const control = $("steamvr-uninstall");
    if (!control.disabled && window.confirm("SteamVRドライバーの登録を解除しますか？"))
      return action(control, () => changeSteamVr("/uninstall", "POST"));
  });
  bind("pairing-open", async () => {
    const invite = await request("/api/admin/pairing/open", "POST"); clearQr();
    state.pairing = { ...state.pairing, pairing_open: true, expires_at_ms: invite?.expires_at_ms }; updateInvite();
  });
  bind("pairing-close", async () => {
    await request("/api/admin/pairing/close", "POST"); state.pairing = { ...state.pairing, pairing_open: false, expires_at_ms: null }; updateInvite();
  });
  bind("usb-refresh", loadUsb);
  bind("demo-calibrate", async () => {
    demoPhase = "demoStarting";
    renderGuidance();
    try {
      await request("/api/admin/demo/calibrate", "POST");
    } catch (error) {
      demoPhase = "demoFailed";
      throw error;
    }
    preview.refresh();
    demoPhase = "demoRunning";
    return locale[demoPhase];
  });
  bind("usb-download-retry", async () => {
    const result = await request("/api/admin/setup/download", "POST");
    if (result?.started === true && state.status?.setup) {
      state.status.setup = { ...state.status.setup, usb_inference: "downloading", download: null, download_error: null };
      renderStatus(state.status);
    }
    return result?.started === true ? "ダウンロードを開始しました。進捗を確認してください。" : "取得処理の状態を更新します。";
  });
  $("board-form").addEventListener("input", () => { state.boardLoaded = true; clearBoard(); });
  form("board-form", async values => { await request("/api/admin/calibration/board", "PUT", boardPayload(values)); state.boardLoaded = true; clearBoard(); });
  form("profile-form", async () => {
    const key = $("profile-camera").value, file = $("profile-file").files[0];
    if (!key || !file) throw new Error("カメラとJSONファイルを選択してください。");
    if (file.size > 8192) throw new Error("プロファイルJSONは8 KiB以下にしてください。");
    let profile; try { profile = JSON.parse(await file.text()); } catch { throw new Error("プロファイルJSONの構文が不正です。"); }
    if (!profile || typeof profile !== "object" || Array.isArray(profile)) throw new Error("プロファイルはJSONオブジェクトで指定してください。");
    await request(`/api/admin/calibration/${encoded(key)}/import`, "POST", profile);
  });
  bind("profile-delete", async () => { const key = $("profile-camera").value; if (!key) throw new Error("対象カメラを選択してください。"); await request(`/api/admin/calibration/${encoded(key)}`, "DELETE"); });
  bind("vr-calibration-primary", async () => {
    const session = state.status?.vr_calibration;
    const suffix = session?.phase === "collecting" ? "finish" : session?.phase === "review" && session.result?.passed === true ? "accept" : "start";
    await request(`/api/admin/vr-calibration/${suffix}`, "POST");
    return suffix === "finish" ? "収集を終了しました。校正を計算しています。" : suffix === "accept" ? "校正を採用しました。床とVR空間の状態を確認してください。" : "収集を開始しました。画面の案内に沿って動いてください。";
  });
  bind("vr-calibration-cancel", () => request("/api/admin/vr-calibration/cancel", "POST"));
  form("floor-form", async values => {
    const height = typeof values.height_m === "string" && values.height_m.trim() ? Number(values.height_m) : NaN;
    if (!Number.isFinite(height)) throw new Error("床の高さを有限の数値で入力してください。");
    await request("/api/admin/floor/manual", "POST", { height_m: height });
    return "床の高さを設定しました。VR空間の確認は引き続き必要です。";
  });
  bind("auto-start", () => request("/api/admin/alignment/auto/start", "POST"));
  bind("auto-finish", () => request("/api/admin/alignment/auto/finish", "POST"));
  for (const id of ["auto-cancel", "contact-cancel"]) bind(id, async () => { await request("/api/admin/alignment/cancel", "POST"); state.points = []; renderContact({}); });
  form("alignment-form", async values => {
    const payload = alignmentPayload(values); await request("/api/admin/alignment/start", "POST", payload);
    state.points = payload.points.map(point => ({ ...point, validation: payload.validation_point_ids.includes(point.id), samples_left: 0, samples_right: 0 }));
    renderContact({ method: "contact" });
  });
  bind("alignment-finish", () => request("/api/admin/alignment/finish", "POST"));
  bind("metrics-refresh", async () => { set("metrics-json", JSON.stringify(await request("/api/admin/metrics"), null, 2)); });

  function schedulePoll(delay = 1000) {
    clearTimeout(state.timer); if (!document.hidden && !state.poll) state.timer = setTimeout(poll, delay);
  }
  async function poll() {
    if (document.hidden || state.poll) return;
    const controller = new AbortController(), started = performance.now(); state.poll = controller; state.refreshRequested = false;
    try {
      const results = await Promise.allSettled([request("/api/admin/status", "GET", undefined, controller.signal), request("/api/admin/state", "GET", undefined, controller.signal)]);
      if (controller.signal.aborted || document.hidden) return;
      const errors = [];
      for (let i = 0; i < results.length; i++) {
        const result = results[i];
        if (result.status === "fulfilled" && result.value && typeof result.value === "object" && !Array.isArray(result.value)) {
          if (i === 0) { state.status = result.value; renderStatus(result.value); }
          else { state.pairing = result.value; renderPairing(result.value); }
        } else errors.push(result.status === "rejected" ? result.reason.message : "管理状態の応答形式が不正です。");
      }
      updateInvite();
      state.connectionChecked = true; state.reachable = errors.length === 0; renderGuidance();
      set("connection", errors.length ? `更新失敗（表示は最終取得値）: ${errors.join(" / ")}` : `接続中 · v${text(state.status?.app_version)} · ${new Date().toLocaleTimeString("ja-JP")}`);
      $("connection").classList.toggle("error", errors.length > 0);
      $("connection").className = "chip " + (errors.length ? "bad" : "ok");
    } catch (error) { state.connectionChecked = true; state.reachable = false; renderGuidance(); set("connection", "更新失敗: " + error.message); $("connection").className = "chip bad"; }
    finally { if (state.poll === controller) state.poll = null; schedulePoll(state.refreshRequested ? 0 : Math.max(0, 1000 - (performance.now() - started))); }
  }
  document.addEventListener("visibilitychange", () => {
    clearTimeout(state.timer);
    if (document.hidden) { state.poll?.abort(); set("connection", "ページ非表示中: 状態更新を停止（表示は最終取得値）"); clearQr(); clearBoard(); }
    else schedulePoll(0);
  });
  window.addEventListener("pagehide", () => { clearTimeout(state.timer); state.poll?.abort(); clearQr(); clearBoard(); });
  schedulePoll(0); if (!document.hidden) loadUsb().catch(() => {});
}
