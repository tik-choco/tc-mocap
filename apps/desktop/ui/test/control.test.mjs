import test from "node:test";
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import vm from "node:vm";
import * as helpers from "../format.js";
import { copy } from "../copy.js";
import { createPreview } from "../preview.js";
import { previewFixture } from "./preview-fixture.mjs";
import { visibleText } from "./visible-text.mjs";

const source = (await readFile(new URL("../app.js", import.meta.url), "utf8")).replace(/^\uFEFF?import[^\n]+\n/gm, "");
const html = await readFile(new URL("../index.html", import.meta.url), "utf8");

test("camera chips display localized text for each status", async () => {
  const page = pageHarness({ languages: ["en"] });
  page.status.cameras = ["Active", "Calibrating", "Disconnected"].map((state, index) => ({
    key: `0:${index + 1}`, label: `Camera ${index + 1}`, state,
  }));
  await page.settle();
  await page.poll();
  const language = page.elements.get("language");
  const chips = page.elements.get("camera-chips");
  for (const [code, expected] of [
    ["en", ["OK", "Check", "Error"]],
    ["ja", ["正常", "要確認", "エラー"]],
    ["zh-CN", ["正常", "需检查", "错误"]],
  ]) {
    if (language.value !== code) {
      language.value = code;
      await language.emit("change");
    }
    const links = chips.querySelectorAll("a");
    assert.equal(links.length, expected.length);
    links.forEach((chip, index) => {
      assert.ok(chip.children.some(child => !child.hidden && child.textContent === expected[index]));
      assert.equal(chip["aria-label"], `Camera ${index + 1}: ${expected[index]}`);
    });
  }
});

test("stop stays visible and privacy limits are collected in the collapsed footer", () => {
  const header = html.match(/<header\b[\s\S]*?<\/header>/)?.[0] ?? "";
  const cameras = html.match(/<section id="cameras"[\s\S]*?<\/section>/)?.[0] ?? "";
  const body = html.match(/<article id="body-calibration-panel"[\s\S]*?<\/article>/)?.[0] ?? "";
  const vr = html.match(/<div id="vr-calibration-panel">[\s\S]*?<details>/)?.[0] ?? "";
  const footer = html.match(/<footer>[\s\S]*?<\/footer>/)?.[0] ?? "";
  assert.match(html, /id="emergency"[^>]*>緊急停止/);
  assert.match(html, /スマホ撮影は端末で停止/);
  assert.doesNotMatch(header, /接続|出力|セットアップ/);
  assert.match(cameras, /招待QRは他人に共有しない/);
  assert.match(body.split("<details>")[0], /周囲の安全を確保/);
  assert.match(vr, /周囲の安全を確保/);
  assert.match(footer, /<details lang="ja"><summary id="privacy-label">プライバシー<\/summary>/);
  assert.match(footer, /公開Nostrリレー/);
  assert.match(footer, /VRChat側で扱われ/);
  assert.match(footer, /外部監査と実機精度は未検証/);
});

class Element {
  constructor(tag = "div", id = "") {
    this.tagName = tag; this.id = id; this.children = []; this.dataset = {}; this.events = {};
    this.disabled = false; this.hidden = false; this.value = ""; this.classes = new Set();
    this.classList = { toggle: (name, enabled) => enabled ? this.classes.add(name) : this.classes.delete(name) };
  }
  set textContent(value) { this.content = String(value); this.children = []; }
  get textContent() { return (this.content ?? "") + this.children.map(c => c.textContent).join(""); }
  append(...children) { for (const child of children) { child.parent = this; this.children.push(child); } }
  replaceChildren(...children) { this.content = ""; this.children = []; this.append(...children); }
  remove() { this.parent.children = this.parent.children.filter(c => c !== this); }
  setAttribute(name, value) { this[name] = value; }
  removeAttribute(name) { delete this[name]; }
  addEventListener(name, callback) { (this.events[name] ??= []).push(callback); }
  emit(name, event = {}) { return Promise.all((this.events[name] ?? []).map(callback => callback(event))); }
  focus() { this.focused = true; }
  querySelectorAll(tag) { return this.children.flatMap(c => [...(c.tagName === tag ? [c] : []), ...c.querySelectorAll(tag)]); }
  querySelector() { return this.submit; }
}

export function pageHarness({ holdStatus = false, statusError = null, holdQr = false, qrError = false, holdPath = null, failPath = null, failOncePath = null, rejectOncePath = null, previewError = null, previewResponse = previewFixture(), languages = ["ja"], storage = new Map() } = {}) {
  const elements = new Map([...html.matchAll(/<([a-z]+)[^>]*\bid="([^"]+)"[^>]*>/g)].map(m => {
    const element = new Element(m[1], m[2]); element.hidden = /\shidden(?:\s|>)/.test(m[0]);
    return [m[2], element];
  }));
  for (const element of elements.values()) if (element.tagName === "form") element.submit = element.id === "alignment-form" ? elements.get("contact-start") : new Element("button");
  const document = new Element(); document.hidden = false; document.documentElement = { lang: "ja" };
  document.getElementById = id => elements.get(id); document.createElement = tag => new Element(tag);
  const labeledElements = [...html.matchAll(/<([a-z][a-z\d]*)\b[^<>]*\sdata-aria-label="([^"]+)"[^<>]*>/g)]
    .map(([tag, name, key]) => {
      const id = tag.match(/\sid="([^"]+)"/)?.[1];
      const element = id ? elements.get(id) : new Element(name);
      element.dataset.ariaLabel = key;
      element.setAttribute("aria-label", tag.match(/\saria-label="([^"]+)"/)?.[1]);
      return element;
    });
  document.querySelectorAll = selector => selector === "[data-aria-label]" ? labeledElements : [];
  const requests = [], timers = new Map(), frames = new Map(), revoked = [], blobs = [], formValues = new Map();
  let timerId = 0, inviteNumber = 0, resolveQr, resolveHeld, clockOffset = 0;
  class TestDate extends Date { static now() { return Date.now() + clockOffset; } }
  const status = { app_version: "test", output_enabled: true, link: { signaling: "connected", room_joined: true },
    setup: { usb_inference: "model_missing", auto_download_models: true, download: null, download_error: null,
      board: { board_id: "default", squares_x: 7, squares_y: 5, square_m: 0.04, marker_m: 0.03 } },
    cameras: [{ key: "0:1", label: "<b>camera</b>", source: "usb", state: "Calibrating", calibration: { state: "collecting", session: {
      stage: "intrinsics", fit_views: 9, validation_views: 3, coverage: 0.5, coverage_grid: { cols: 2, rows: 2, cells: [true, false, true, false] },
      tilt_spread_deg: 30, world_views: 0, ready: false, hint: "MoveToUncoveredArea", error: null } }, monitor: { status: "Ok", ewma_px: 1.4 }, clock: null, constraints: ["focus_unlocked"] }],
    trackers: [{ role: "Hip", mode: "Predicted", observation_age_ms: null }], alignment: { state: "none", method: null }, osc: { sending: false },
    vr_calibration: { phase: "idle", progress: [], result: null, error: null }, floor: { state: "pending", reason: "need_two_cameras" }, vr_space: { state: "pending" } };
  const pairing = { pairing_open: false, expires_at_ms: null, pending: [{ pending_id: "pending-a", label: "<b>phone</b>", sas: "012345", device_id: "18446744073709551615" }],
    devices: [{ device_id: "18446744073709551615", label: "phone-a", connected: true }] };
  const usb = [{ index: 1, label: "USB camera", modes: [{ width: 640, height: 480, fps: 30, format: "NV12" }, { width: 1280, height: 720, fps: 60, format: "NV12" }] }];
  const window = new Element(); window.location = { hash: "" };
  window.localStorage = { getItem: key => storage.get(key), setItem: (key, value) => storage.set(key, value) };
  window.confirm = () => true;
  window.requestAnimationFrame = callback => { const id = ++timerId; frames.set(id, callback); return id; };
  window.cancelAnimationFrame = id => frames.delete(id);
  const context = { ...helpers, copy, createPreview, document, window, navigator: { languages },
    URL: { createObjectURL: blob => { blobs.push(blob); return `blob:asset-${blobs.length}`; }, revokeObjectURL: url => revoked.push(url) },
    Headers, AbortSignal, AbortController, TextEncoder, Date: TestDate, performance: { now: () => clockOffset },
    FormData: class { constructor(form) { return new Map(Object.entries(formValues.get(form.id) ?? {})); } },
    setTimeout: (callback, delay) => { const id = ++timerId; timers.set(id, { callback, delay }); return id; }, clearTimeout: id => timers.delete(id),
    fetch: async (path, options) => {
      requests.push({ path, options });
      if (path === holdPath) await new Promise(resolve => { resolveHeld = resolve; });
      if (path === rejectOncePath) {
        rejectOncePath = null;
        throw new TypeError("Failed to fetch");
      }
      if (path === failPath || path === failOncePath) {
        if (path === failOncePath) failOncePath = null;
        return Response.json({ error: "gate_failed", message: "<b>品質ゲートに不合格</b>" }, { status: 422 });
      }
      let value;
      if (path === "/api/admin/status") {
        if (holdStatus) return new Promise((_, reject) => options.signal.addEventListener("abort", () => reject(options.signal.reason), { once: true }));
        if (statusError) return Response.json({ error: "unavailable", message: statusError }, { status: 503 });
        value = status;
      } else if (path === "/api/admin/state") value = pairing;
      else if (path === "/api/admin/preview") {
        if (previewError) return Response.json({ message: "not available" }, { status: previewError });
        value = previewResponse;
      }
      else if (path === "/api/admin/usb/devices") value = usb;
      else if (path === "/api/admin/setup/download") {
        const started = status.setup.usb_inference !== "downloading" && status.setup.usb_inference !== "ready";
        if (started) { status.setup.usb_inference = "downloading"; status.setup.download_error = null; }
        return Response.json({ started }, { status: 202 });
      }
      else if (path.startsWith("/api/admin/vr-calibration/")) {
        const session = status.vr_calibration;
        if (path.endsWith("start")) { session.phase = "collecting"; session.progress = [{ key: "0:1", label: "camera-a", hint: "KeepEarsVisible", samples: [1, 2, 3], duration_s: 1 }]; session.result = null; session.error = null; }
        else if (path.endsWith("finish")) session.phase = "solving";
        else if (path.endsWith("accept")) session.phase = "accepted";
        else if (path.endsWith("cancel")) { session.phase = "idle"; session.progress = []; session.result = null; }
        return new Response(null, { status: 204 });
      }
      else if (path === "/api/admin/floor/manual") { status.floor = { state: "ready", source: "manual", height_m: JSON.parse(options.body).height_m }; return new Response(null, { status: 204 }); }
      else if (path === "/api/admin/output") { status.output_enabled = JSON.parse(options.body).enabled; return new Response(null, { status: 204 }); }
      else if (path === "/api/admin/steamvr") {
        const { enabled } = JSON.parse(options.body);
        Object.assign(status.steamvr, { enabled, sending: false, disabled_reason: enabled ? "recalibration_required" : "disabled" });
        status.osc.disabled_reason = enabled ? "steamvr_mode" : null;
        value = status.steamvr;
      } else if (path === "/api/admin/steamvr/install" || path === "/api/admin/steamvr/uninstall") {
        const steamVr = status.steamvr;
        if (steamVr.steamvr_running) return Response.json({ error: "steamvr_running" }, { status: 409 });
        const installed = path.endsWith("/install");
        Object.assign(steamVr, { installed, registered: installed, restart_required: installed });
        if (steamVr.enabled) steamVr.disabled_reason = installed ? "restart_required" : "not_installed";
        value = steamVr;
      }
      else if (path === "/api/admin/pairing/open") {
        pairing.pairing_open = true; pairing.expires_at_ms = Date.now() + 120000 + ++inviteNumber;
        value = { invite_id: `invite-${inviteNumber}`, expires_at_ms: pairing.expires_at_ms };
      } else if (path === "/api/admin/pairing/close") { pairing.pairing_open = false; pairing.expires_at_ms = null; return new Response(null, { status: 204 }); }
      else if (path === "/api/admin/pairing/qr.svg" || path === "/api/admin/calibration/board.svg") {
        const make = () => new Response("<svg></svg>", { status: qrError && path.endsWith("qr.svg") ? 503 : 200, headers: { "Content-Type": "image/svg+xml" } });
        if (holdQr && path.endsWith("qr.svg")) return new Promise(resolve => { resolveQr = () => resolve(make()); });
        return make();
      } else if (path.endsWith("/session/finish")) {
        status.cameras[0].calibration = { state: "valid", session: null, reproj_median_px: 1.2, reproj_p95_px: 2.4 };
        value = { ok: true, quality: { reproj_median_px: 1.2, reproj_p95_px: 2.4 } };
      } else if (path.endsWith("/session/world")) { status.cameras[0].calibration.session.stage = "world"; status.cameras[0].calibration.session.ready = false; return new Response(null, { status: 204 }); }
      else if (path.startsWith("/api/admin/alignment/auto/")) {
        status.alignment = path.endsWith("start") ? { state: "collecting", method: "auto", progress: { samples: 420, coverage: .7, hint: "RaiseHands", ready: false } } : { state: "valid", method: "auto" };
        return new Response(null, { status: 204 });
      } else if (path === "/api/admin/alignment/start") { status.alignment = { state: "collecting", method: "contact" }; return new Response(null, { status: 204 }); }
      else if (path === "/api/admin/alignment/cancel") { status.alignment = { state: "none", method: null }; return new Response(null, { status: 204 }); }
      else if (path.endsWith("/usb/1/start")) {
        status.cameras[0].index = 1; status.cameras[0].state = "WarmingUp";
        value = { width: 1280, height: 720, fps: 60, format: "NV12" };
      }
      else if (path.endsWith("/usb/1/stop")) { status.cameras[0].state = "Disconnected"; return new Response(null, { status: 204 }); }
      else if (path === "/api/admin/metrics") value = { samples: 1 };
      else if (path.startsWith("/api/admin/")) return new Response(null, { status: 204 });
      else throw new Error(`Unexpected route: ${path}`);
      return Response.json(value);
    },
  };
  vm.runInNewContext(source, context);
  async function poll() {
    const queued = [...timers].find(([, timer]) => timer.callback.name === "poll");
    assert.ok(queued, "visible page has a scheduled poll"); timers.delete(queued[0]); await queued[1].callback();
  }
  const settle = async () => { await new Promise(resolve => setImmediate(resolve)); };
  return { elements, document, window, requests, timers, frames, poll, revoked, blobs, settle, status, pairing, formValues,
    draw: time => { const frame = [...frames][0]; assert.ok(frame); frames.delete(frame[0]); frame[1](time); },
    releaseQr: () => resolveQr(), releaseHeld: () => resolveHeld(), expireInvite: () => { pairing.expires_at_ms = Date.now() - 1; },
    advanceClock: milliseconds => { clockOffset += milliseconds; } };
}
const buttons = element => element.querySelectorAll("button");

test("first screen stays within its visible text budget", async () => {
  const page = pageHarness(); await page.poll();
  const visible = visibleText(html, page.elements);
  console.log(`Admin visible characters: ${[...visible].length}`);
  assert.ok([...visible].length <= 250, visible);
  assert.doesNotMatch(visible, /\d|fps|p95|px|ms/);
  assert.equal(page.elements.get("settings").open, undefined);
  assert.equal(page.elements.get("preview").hidden, false);
  assert.equal(page.elements.get("cameras").hidden, true);
  page.status.setup.hand_model = "missing"; await page.poll();
  assert.match(visibleText(html, page.elements), /指モデル未取得取得/);
  assert.ok(visibleText(html, page.elements).length <= 250);
  await page.elements.get("next-action-link").emit("click");
  assert.equal(page.elements.get("settings").open, true);
});

function steamVrFixture(fields = {}) {
  return { enabled: false, installed: false, registered: false, steamvr_found: true, steamvr_running: false,
    restart_required: false, driver_connected: false, driver_version: null,
    device_age_ms: { head: null, left_hand: null, right_hand: null }, echo_error_mm: null,
    sending: false, rate_hz: 60, disabled_reason: "disabled", last_error: null, ...fields };
}

test("SteamVR card renders setup, connection, sending, and output gate states", async () => {
  const page = pageHarness(), element = id => page.elements.get(id);
  await page.poll();
  assert.equal(element("steamvr-enabled").disabled, true);
  for (const [fields, expected] of [
    [{}, "未登録"],
    [{ steamvr_found: false }, "SteamVR未検出"],
    [{ enabled: true, installed: true, disabled_reason: "not_registered" }, "未登録"],
    [{ enabled: true, installed: true, registered: true, restart_required: true, disabled_reason: "restart_required" }, "SteamVRの再起動が必要"],
    [{ enabled: true, installed: true, registered: true, disabled_reason: "driver_not_connected" }, "ドライバー接続待ち"],
    [{ enabled: true, installed: true, registered: true, driver_connected: true, disabled_reason: "floor_required" }, "床の確認が必要"],
    [{ enabled: true, installed: true, registered: true, driver_connected: true, disabled_reason: "space_mismatch" }, "空間不一致"],
    [{ enabled: true, installed: true, registered: true, driver_connected: true, disabled_reason: null, sending: true, echo_error_mm: 0.7 }, "送信中"],
  ]) {
    page.status.steamvr = steamVrFixture(fields);
    page.status.osc = { enabled: false, disabled_reason: fields.enabled ? "steamvr_mode" : null };
    await page.poll();
    assert.equal(element("steamvr-state").textContent, expected);
    assert.equal(element("steamvr-enabled").checked, fields.enabled === true);
    assert.equal(element("steamvr-install").disabled, fields.steamvr_found === false);
    if (fields.enabled) assert.equal(element("osc-state").textContent, "SteamVRモード中");
    assert.ok([...visibleText(html, page.elements)].length <= 250);
  }
  assert.equal(element("steamvr-echo").textContent, "エコー誤差: 0.7 mm");
  assert.equal(element("steamvr-state").className, "chip ok");
  assert.match(element("vr-calibration-prerequisite").textContent, /SteamVR.*HMD.*コントローラー/);
  assert.equal(element("steamvr-fbt-hint").hidden, false);
  assert.equal(element("osc-fbt-hint").hidden, true);
  page.window.location.hash = "#tracking"; await page.window.emit("hashchange");
  assert.doesNotMatch(visibleText(html, page.elements), /通常のFBTキャリブレーション/);
  element("steamvr-details").open = true;
  assert.match(visibleText(html, page.elements), /VRChatでは「OSCトラッカー」を使わず、通常のFBTキャリブレーションを行ってください/);
  page.status.steamvr.last_error = "bind_failed"; await page.poll();
  assert.equal(element("steamvr-error").hidden, false);
  assert.match(element("steamvr-error").textContent, /ポート/);
});

test("SteamVR controls use the guarded API and confirm before unregistering", async () => {
  const page = pageHarness(), element = id => page.elements.get(id);
  page.status.steamvr = steamVrFixture(); await page.poll();
  await element("steamvr-install").emit("click");
  assert.equal(element("steamvr-state").textContent, "SteamVRの再起動が必要");
  element("steamvr-enabled").checked = true; await element("steamvr-enabled").emit("change");
  assert.match(element("action-message").textContent, /SteamVR.*再校正/);
  await page.poll();
  assert.equal(element("osc-toggle").disabled, true);
  assert.equal(element("vmc-quick").disabled, false);
  assert.match(element("vr-calibration-hint").textContent, /再校正/);
  element("steamvr-enabled").checked = false; await element("steamvr-enabled").emit("change");
  assert.match(element("action-message").textContent, /VRChatのOSC.*再校正/);
  assert.match(element("vr-calibration-prerequisite").textContent, /VRChat.*OSC/);
  assert.equal(element("steamvr-fbt-hint").hidden, true);
  page.window.confirm = message => { assert.match(message, /登録を解除/); return false; };
  await element("steamvr-uninstall").emit("click");
  assert.equal(page.requests.some(r => r.path.endsWith("/uninstall")), false);
  page.window.confirm = () => true; await element("steamvr-uninstall").emit("click");
  assert.deepEqual(page.requests.filter(r => r.path.startsWith("/api/admin/steamvr")).map(({ path, options }) =>
    [path, options.method, options.body, options.headers["X-Mocap-Admin"]]), [
    ["/api/admin/steamvr/install", "POST", undefined, "1"],
    ["/api/admin/steamvr", "PUT", '{"enabled":true}', "1"],
    ["/api/admin/steamvr", "PUT", '{"enabled":false}', "1"],
    ["/api/admin/steamvr/uninstall", "POST", undefined, "1"],
  ]);
  assert.equal(element("steamvr-uninstall").disabled, true);
});

test("SteamVR registration conflicts show how to retry, and a failed toggle restores its value", async () => {
  const page = pageHarness({ failPath: "/api/admin/steamvr" }), element = id => page.elements.get(id);
  page.status.steamvr = steamVrFixture({ steamvr_running: true, registered: true, installed: true }); await page.poll();
  for (const id of ["steamvr-install", "steamvr-uninstall"]) {
    await element(id).emit("click");
    assert.equal(element("action-message").textContent, "SteamVRを終了してから実行してください");
    assert.equal(element(id).disabled, false);
  }
  element("steamvr-enabled").checked = true; await element("steamvr-enabled").emit("change");
  assert.equal(element("steamvr-enabled").checked, false);
  assert.equal(element("steamvr-enabled").disabled, false);
});

test("the hand model chip stays hidden in demo mode and in offline setup before cameras are added", async () => {
  const page = pageHarness(), chip = page.elements.get("hand-model-chip");
  page.status.setup.auto_download_models = false;
  page.status.setup.hand_model = "missing";
  page.status.demo = true;
  page.status.cameras = [{ ...page.status.cameras[0], source: "demo" }];
  await page.poll();
  assert.equal(chip.hidden, true);

  page.status.demo = false;
  page.status.cameras = [];
  await page.poll();
  assert.equal(chip.hidden, true);
});

test("hand model fetch stays available with a camera and auto download off, only for missing assets", async () => {
  const page = pageHarness(); page.status.setup.auto_download_models = false;
  for (const value of [undefined, "ready", "downloading", "disabled"]) {
    page.status.setup.hand_model = value; await page.poll();
    assert.equal(page.elements.get("hand-model-chip").hidden, true);
  }
  for (const value of ["missing", "download_failed"]) {
    page.status.setup.hand_model = value; await page.poll();
    assert.equal(page.elements.get("hand-model-chip").hidden, false);
    await page.elements.get("hand-model-download").emit("click");
  }
  const calls = page.requests.filter(r => r.path === "/api/admin/setup/download");
  assert.equal(calls.length, 2);
  for (const { options } of calls) { assert.equal(options.method, "POST"); assert.equal(options.headers["X-Mocap-Admin"], "1"); }
});

test("compact output controls preserve VMC settings and can recover from emergency stop", async () => {
  const page = pageHarness(); page.status.vmc = { enabled: true, target: "192.0.2.1:39539", idle_unseen: true };
  page.status.output_enabled = false; await page.poll();
  await page.elements.get("vmc-quick").emit("click");
  const calls = page.requests.filter(r => r.options.method !== "GET");
  assert.deepEqual(JSON.parse(calls[0].options.body), { enabled: true, target: "192.0.2.1:39539", idle_unseen: true });
  assert.deepEqual(JSON.parse(calls[1].options.body), { enabled: true });
});

test("VMC controls preserve edits and use guarded PUT independently of OSC", async () => {
  const page = pageHarness();
  page.status.vmc = { enabled: false, target: "127.0.0.1:39539", idle_unseen: false, disabled_reason: "disabled" };
  page.status.accuracy = { level:"low", cameras:1, regions:{head:"measured",torso:"inferred",left_arm:"held",right_arm:"lost"} };
  await page.poll();
  assert.equal(page.elements.get("accuracy-level").textContent, "精度: 低（カメラ1台）");
  assert.equal(page.elements.get("accuracy-regions").children.length, 6);
  assert.match(page.elements.get("accuracy-regions").textContent, /胴体: 補間.*左腕: 保持.*右腕: 未追跡/);
  const form = page.elements.get("vmc-form"), target = page.elements.get("vmc-target");
  target.value = "192.0.2.1:39539"; await form.emit("input"); await page.poll();
  assert.equal(target.value, "192.0.2.1:39539");
  page.elements.get("vmc-enabled").checked = true; page.elements.get("vmc-idle").checked = true;
  await form.emit("submit", {preventDefault(){}}); await page.settle();
  const call = page.requests.find(r => r.path === "/api/admin/vmc");
  assert.equal(call.options.method, "PUT"); assert.equal(call.options.headers["X-Mocap-Admin"], "1");
  assert.equal(call.options.mode, "same-origin");
  assert.deepEqual(JSON.parse(call.options.body), {enabled:true,target:"192.0.2.1:39539",idle_unseen:true});
  await page.elements.get("osc-toggle").emit("click"); await page.settle();
  const osc = page.requests.find(r => r.path === "/api/admin/output");
  assert.deepEqual(JSON.parse(osc.options.body), {enabled:true,osc_enabled:false});
});

test("one camera starts body calibration and a later camera can join its world", async () => {
  const page = pageHarness(); await page.poll();
  assert.equal(page.elements.get("body-start").disabled, false);
  page.status.cameras[0].calibration = { state:"valid", world:"body_floor" };
  page.status.cameras.push({key:"0:2",label:"second",state:"Calibrating",calibration:{state:"none"}});
  await page.poll();
  assert.equal(page.elements.get("body-add-controls").hidden, false);
  assert.equal(page.elements.get("body-add-camera").value, "0:2");
  await page.elements.get("body-add-start").emit("click"); await page.settle();
  const call = page.requests.find(r => r.path === "/api/admin/body-calibration/start");
  assert.deepEqual(JSON.parse(call.options.body), {mode:"add_camera",cameras:["0:2"]});
});
const findButton = (element, caption) => buttons(element).find(b => b.textContent === caption);

async function previewPoll(page) {
  const queued = [...page.timers].find(([, timer]) => timer.callback.name === "pollPreview");
  assert.ok(queued, "visible preview has a scheduled request");
  page.timers.delete(queued[0]); await queued[1].callback();
}

test("an empty preview names the demo button when it is available in each language", async () => {
  for (const [language, empty, demo] of [
    ["ja", "動きはまだありません。", "「動きのプレビューを開始」を押すと、骨格の動きを確認できます。"],
    ["en", "No motion yet.", "Select “Start motion preview” to see the skeleton move."],
    ["zh-CN", "暂无动作。", "点击“启动动作预览”查看骨架动作。"],
  ]) {
    const page = pageHarness({ languages: [language], previewResponse: { world: "none", age_ms: 0 } });
    const summary = page.elements.get("preview-summary");
    assert.equal(summary.textContent, empty);
    page.status.demo = true;
    await page.poll();
    await previewPoll(page);
    assert.equal(summary.textContent, `${empty} ${demo}`);
    assert.equal(summary.lang, language);
  }
});

test("page and preview summary follow language switches before and after motion arrives", async () => {
  const page = pageHarness();
  const selector = page.elements.get("language"), summary = page.elements.get("preview-summary");

  selector.value = "en";
  await selector.emit("change");
  assert.equal(page.document.documentElement.lang, "en");
  assert.equal(summary.lang, "en");
  assert.equal(summary.textContent, "No motion yet.");

  await previewPoll(page);
  assert.equal(summary.lang, "en");
  assert.match(summary.textContent, /3D joints 25\/25/);
  for (const [language, text] of [["zh-CN", "3D 关节"], ["ja", "3D関節"]]) {
    selector.value = language;
    await selector.emit("change");
    assert.equal(page.document.documentElement.lang, language);
    assert.equal(summary.lang, language);
    assert.ok(summary.textContent.startsWith(text));
  }
});

test("preview is reachable before setup and polls only while its section and document are visible", async () => {
  const page = pageHarness(); await page.poll();
  assert.equal(page.requests.some(r => r.path.endsWith("/preview")), false);
  page.window.location.hash = "#preview"; await page.window.emit("hashchange");
  assert.equal(page.elements.get("preview").hidden, false); assert.equal(page.elements.get("cameras").hidden, true);
  assert.equal(page.elements.get("step-heading").textContent, "3Dプレビュー");
  assert.equal(page.elements.get("nav-preview")["aria-current"], "step");
  assert.equal(page.elements.get("preview-summary").textContent, "動きはまだありません。");
  await previewPoll(page); page.draw(50);
  assert.match(page.elements.get("preview-summary").textContent, /25\/25.*2台.*VR入力 なし.*床ボード基準/);
  assert.equal(page.elements.get("preview-views").children.length, 2);
  assert.match(page.elements.get("preview-views").textContent, /検出 25\/25/);
  const pending = [...page.timers.values()].find(timer => timer.callback.name === "pollPreview"); assert.ok(pending.delay >= 100);
  const request = page.requests.find(r => r.path.endsWith("/preview"));
  assert.equal(request.options.headers["X-Mocap-Admin"], "1"); assert.equal(request.options.cache, "no-store"); assert.equal(request.options.redirect, "error");
  page.advanceClock(1200); page.draw(1300); assert.match(page.elements.get("preview-state").textContent, /更新が止まっています/);
  page.window.location.hash = "#tracking"; await page.window.emit("hashchange");
  assert.equal(page.frames.size, 1); assert.equal([...page.timers.values()].some(t => t.callback.name === "pollPreview"), true);
  page.window.location.hash = "#preview"; await page.window.emit("hashchange");
  assert.equal(page.frames.size, 1);
  page.document.hidden = true; await page.document.emit("visibilitychange");
  assert.equal(page.frames.size, 0); assert.equal([...page.timers.values()].some(t => t.callback.name === "pollPreview"), false);
  page.document.hidden = false; await page.document.emit("visibilitychange");
  assert.equal(page.frames.size, 1);
});

test("older preview APIs show a concise 404 state and stop retrying until reopened", async () => {
  const page = pageHarness({ previewError: 404 });
  page.window.location.hash = "#preview"; await page.window.emit("hashchange"); await previewPoll(page);
  assert.match(page.elements.get("preview-state").textContent, /未対応.*更新/);
  assert.equal([...page.timers.values()].some(t => t.callback.name === "pollPreview"), false);
  page.draw(100); assert.match(page.elements.get("preview-state").textContent, /未対応/);
});

test("avatar upload shares same-origin admin guards and sends raw bytes with a bounded binary type", async () => {
  const page = pageHarness(); page.window.location.hash = "#preview"; await page.window.emit("hashchange"); await page.settle();
  const file = { name:"avatar.vrm",size:1024 }, input = page.elements.get("avatar-file"); input.files = [file];
  await input.emit("change");
  const upload = page.requests.find(r=>r.path === "/api/admin/avatar" && r.options.method === "PUT");
  assert.ok(upload); assert.equal(upload.options.body,file);
  assert.equal(upload.options.headers["X-Mocap-Admin"],"1"); assert.equal(upload.options.headers["Content-Type"],"application/octet-stream");
  assert.equal(upload.options.mode,"same-origin"); assert.equal(upload.options.redirect,"error"); assert.equal(upload.options.cache,"no-store");
  assert.equal(input.value,"");
});

test("hiding the page aborts pending preview requests and late replies cannot reappear", async () => {
  const page = pageHarness({ holdPath: "/api/admin/preview" });
  page.window.location.hash = "#preview"; await page.window.emit("hashchange");
  const pending = previewPoll(page); await page.settle();
  const request = page.requests.find(r => r.path.endsWith("/preview"));
  page.document.hidden = true; await page.document.emit("visibilitychange");
  assert.equal(request.options.signal.aborted, true);
  page.releaseHeld(); await pending;
  assert.equal(page.elements.get("preview-views").children.length, 0); assert.equal(page.frames.size, 0);
  assert.equal([...page.timers.values()].some(t => t.callback.name === "pollPreview"), false);
});

test("demo motion starts from the initial screen using the guarded calibration POST", async () => {
  const page = pageHarness(), start = page.elements.get("demo-calibrate"), setup = page.elements.get("next-action-link");
  await page.poll(); assert.equal(start.hidden, true); assert.equal(setup.hidden, false);
  assert.match(page.elements.get("next-message").textContent, /スマホの番号を確認/);
  page.status.demo = true; await page.poll();
  assert.equal(start.hidden, false); assert.equal(setup.hidden, true);
  assert.match(html, /<aside id="next-action"[^\n]*<button id="demo-calibrate"[^>]*type="button"[^>]*>動きのプレビューを開始/);
  await start.emit("click");
  const request = page.requests.find(r => r.path === "/api/admin/demo/calibrate");
  assert.equal(request.options.method, "POST"); assert.equal(request.options.headers["X-Mocap-Admin"], "1"); assert.equal(request.options.body, undefined);
  assert.match(page.elements.get("next-message").textContent, /VRChat OSC.*VMC/);
  assert.equal(setup.hidden, false);
  assert.equal(setup.href, "#cameras");
  assert.equal(page.elements.get("settings").open, undefined);
  await setup.emit("click");
  assert.equal(page.elements.get("settings").open, true);
  page.window.location.hash = setup.href; await page.window.emit("hashchange");
  assert.equal(page.elements.get("cameras").hidden, false);
});

test("setup starts in a supported browser language and remembers an explicit selection", async () => {
  for (const [languages, expected] of [
    [["en-US"], "en"], [["zh-CN"], "zh-CN"], [["zh-Hans"], "zh-CN"],
    [["fr"], "en"], [["fr", "ja-JP", "zh-CN"], "ja"],
  ]) {
    const page = pageHarness({ languages });
    assert.equal(page.document.documentElement.lang, expected);
    assert.equal(page.elements.get("language").value, expected);
  }
  const storage = new Map();
  const first = pageHarness({ languages: ["en-US"], storage });
  const selector = first.elements.get("language");
  assert.equal(first.elements.get("demo-calibrate").textContent, "Start motion preview");
  selector.value = "ja";
  await selector.emit("change");
  const reopened = pageHarness({ languages: ["zh-CN"], storage });
  assert.equal(reopened.document.documentElement.lang, "ja");
  assert.equal(reopened.elements.get("language").value, "ja");
});

test("changing language updates the demo controls and current status without restarting", async () => {
  const page = pageHarness({ holdPath: "/api/admin/demo/calibrate" });
  const selector = page.elements.get("language");
  const start = page.elements.get("demo-calibrate"), status = page.elements.get("next-message");
  const setup = page.elements.get("next-action-link");
  page.status.demo = true; await page.poll();
  selector.value = "en"; await selector.emit("change");
  assert.equal(page.document.documentElement.lang, "en");
  assert.equal(start.textContent, "Start motion preview");
  assert.match(status.textContent, /without a camera/);
  const starting = start.emit("click");
  assert.match(status.textContent, /Preparing motion preview/);
  selector.value = "zh-CN"; await selector.emit("change");
  assert.equal(page.document.documentElement.lang, "zh-CN");
  assert.equal(start.textContent, "启动动作预览");
  assert.match(status.textContent, /正在准备动作预览/);
  assert.equal(setup.hidden, true);
  page.releaseHeld(); await starting;
  for (const [language, caption, guidance] of [
    ["zh-CN", "设置摄像头", /添加并校准摄像头.*连接 VRChat 时选择 VRChat OSC.*兼容 VMC 的接收程序时选择 VMC/],
    ["en", "Camera setup", /add and calibrate your camera.*VRChat OSC for VRChat.*VMC for a VMC-compatible receiver/],
    ["ja", "カメラのセットアップ", /カメラを追加・校正.*VRChatには VRChat OSC.*VMC対応アプリには VMC/],
  ]) {
    selector.value = language; await selector.emit("change");
    assert.equal(page.document.documentElement.lang, language);
    assert.match(status.textContent, guidance);
    assert.equal(setup.hidden, false);
    assert.equal(setup.textContent, caption);
    assert.equal(setup.href, "#cameras");
  }
  assert.equal(page.requests.filter(request => request.path === "/api/admin/demo/calibrate").length, 1);
});

test("changing language updates every static setup aria-label", async () => {
  const page = pageHarness({ languages: ["en"] });
  const selector = page.elements.get("language");
  const labels = page.document.querySelectorAll("[data-aria-label]");
  assert.ok(labels.length > 0);
  for (const language of ["en", "zh-CN", "ja"]) {
    if (selector.value !== language) {
      selector.value = language;
      await selector.emit("change");
    }
    for (const element of labels) {
      const key = element.dataset.ariaLabel;
      assert.equal(element["aria-label"], copy[language][key], `${language} label for ${key}`);
    }
  }
});

for (const [language, message, connectionHint, serverHint, retry] of [
  ["ja", /プレビューを開始できませんでした/, /ローカルサービスに接続できません.*ターミナル/, /ローカルサービスがエラーを返しました.*ターミナル/, "プレビューを再試行"],
  ["en", /Could not start the preview/, /Could not reach the local service.*terminal/, /local service returned an error.*terminal/, "Retry motion preview"],
  ["zh-CN", /无法启动预览/, /无法连接到本地服务.*终端/, /本地服务返回错误.*终端/, "重试动作预览"],
]) {
  for (const [failure, hint] of [["rejectOncePath", connectionHint], ["failOncePath", serverHint]]) {
    test(`motion preview failure (${failure}) can be retried in ${language}`, async () => {
      const path = "/api/admin/demo/calibrate";
      const page = pageHarness({ languages: [language], [failure]: path });
      const start = page.elements.get("demo-calibrate"), notice = page.elements.get("preview-state");
      page.status.demo = true; await page.poll();
      await start.emit("click");
      await page.poll();
      page.draw(100);
      assert.equal(notice.hidden, false);
      assert.match(notice.textContent, message);
      assert.match(notice.textContent, hint);
      assert.equal(start.textContent, retry);
      assert.equal(page.elements.get("next-action-link").hidden, true);
      assert.equal(start.hidden, false);
      assert.equal(start.disabled, false);
      assert.equal(start.focused, true);
      await start.emit("click");
      assert.equal(page.requests.filter(request => request.path === path).length, 2);
      assert.doesNotMatch(notice.textContent, message);
      assert.notEqual(start.textContent, retry);
    });
  }
}

test("setup steps stay collapsed beside the preview and board setup remains optional", async () => {
  const page = pageHarness(); await page.poll();
  assert.equal(page.elements.get("settings").open, undefined);
  assert.match(html, /<summary>精度を上げる（任意）: ボードを使う<\/summary>/);
  assert.doesNotMatch(html.match(/<details id="optional-board"([^>]*)>/)[1], /\bopen\b/);
  page.window.location.hash = "#vr-calibration"; await page.window.emit("hashchange");
  assert.equal(page.elements.get("settings").open, true);
  assert.equal(page.elements.get("vr-calibration").hidden, false);
  assert.match(page.elements.get("step-heading").textContent, /② 校正方法を選ぶ/);
  assert.equal(page.elements.get("nav-vr-calibration")["aria-current"], "step");
  page.window.location.hash = "#board"; await page.window.emit("hashchange");
  assert.equal(page.elements.get("optional-board").open, true);
  assert.equal(page.elements.get("board").hidden, false);
});

test("VR session primary button follows collection, off-thread solve and passed-only acceptance", async () => {
  const page = pageHarness(); await page.poll();
  const primary = page.elements.get("vr-calibration-primary"), cancel = page.elements.get("vr-calibration-cancel");
  assert.equal(primary.disabled, false); assert.equal(cancel.disabled, true);
  await primary.emit("click"); await page.poll();
  assert.match(page.elements.get("vr-calibration-hint").textContent, /両耳/);
  assert.match(page.elements.get("vr-calibration-cameras").textContent, /camera-a.*両耳.*頭: 1 回.*右手首: 3 回/);
  assert.equal(primary.disabled, true); assert.equal(cancel.disabled, false);
  await primary.emit("click"); assert.equal(page.requests.filter(r => r.path.endsWith("vr-calibration/finish")).length, 0);
  page.status.vr_calibration.progress[0].hint = "Ready"; await page.poll();
  assert.equal(primary.disabled, false); await primary.emit("click"); await page.poll();
  assert.equal(page.elements.get("vr-calibration-solving").hidden, false); assert.equal(primary.disabled, true);
  page.status.vr_calibration.phase = "review";
  page.status.vr_calibration.result = { passed: false, confidence: "SingleCameraUnverified", failed_gates: [{ key: "0:1", gate: "ImageCoverage" }] };
  await page.poll();
  assert.match(primary.textContent, /開始/); assert.match(page.elements.get("vr-calibration-result").textContent, /不合格/);
  assert.match(page.elements.get("vr-calibration-errors").textContent, /画面内の動き/);
  assert.match(page.elements.get("vr-calibration-confidence").textContent, /低信頼.*1台/);
  page.status.vr_calibration.result = { passed: true, confidence: "TwoCameraConsistencyOnly", cameras: [{ key: "0:1", holdout_median_px: 1, holdout_p95_px: 2 }], failed_gates: [] };
  await page.poll(); assert.match(primary.textContent, /この校正を使う/);
  assert.match(page.elements.get("vr-calibration-quality").textContent, /1.0 px.*2.0 px/);
  await primary.emit("click"); await page.poll();
  assert.match(page.elements.get("vr-calibration-result").textContent, /採用/);
  assert.match(page.elements.get("vr-floor-state").textContent, /校正済みカメラ/);
  for (const { options } of page.requests.filter(r => r.path.startsWith("/api/admin/vr-calibration/"))) {
    assert.equal(options.method, "POST"); assert.equal(options.body, undefined);
    assert.equal(options.headers["X-Mocap-Admin"], "1");
  }
});

test("VR failures, cancellation, recenter and manual floor remain explicit", async () => {
  const page = pageHarness(); await page.poll();
  page.status.vr_calibration.phase = "failed"; page.status.vr_calibration.error = "Capacity"; await page.poll();
  assert.match(page.elements.get("vr-calibration-errors").textContent, /収集上限/);
  await page.elements.get("vr-calibration-cancel").emit("click"); await page.poll();
  assert.equal(page.status.vr_calibration.phase, "idle");
  page.status.vr_space = { state: "recalibration_required", reason: "mismatch" }; await page.poll();
  assert.match(page.elements.get("vr-space-state").textContent, /出力を停止.*再校正/);
  assert.match(page.elements.get("osc-state").textContent, /再校正/);
  page.formValues.set("floor-form", { height_m: " " });
  await page.elements.get("floor-form").emit("submit", { preventDefault() {} });
  assert.equal(page.requests.filter(r => r.path === "/api/admin/floor/manual").length, 0);
  page.formValues.set("floor-form", { height_m: "-0.12" });
  await page.elements.get("floor-form").emit("submit", { preventDefault() {} }); await page.poll();
  const request = page.requests.find(r => r.path === "/api/admin/floor/manual");
  assert.deepEqual(JSON.parse(request.options.body), { height_m: -.12 });
  assert.match(page.elements.get("vr-space-state").textContent, /再校正/);
});

test("download status progresses without inventing unknown totals or losing artifact text", async () => {
  const page = pageHarness();
  page.status.setup.usb_inference = "downloading";
  page.status.setup.download = { artifact: "<b>runtime</b>", received_bytes: 0, total_bytes: 2000 };
  await page.poll();
  const progress = page.elements.get("usb-download-progress"), retry = page.elements.get("usb-download-retry");
  assert.equal(page.elements.get("usb-setup").hidden, false); assert.equal(progress.hidden, false);
  assert.equal(progress.value, 0); assert.equal(retry.disabled, true);
  assert.match(page.elements.get("usb-download-message").textContent, /<b>runtime<\/b>.*0 B.*2,000 B.*0.0 %/);
  page.status.setup.download.received_bytes = 1000; await page.poll();
  assert.equal(progress.value, .5); assert.match(page.elements.get("usb-download-message").textContent, /50.0 %/);
  page.status.setup.download = { artifact: "pose", received_bytes: 0, total_bytes: 0 }; await page.poll();
  assert.equal(progress.value, undefined); assert.doesNotMatch(page.elements.get("usb-download-message").textContent, /%/);
  page.status.setup.download = null; await page.poll();
  assert.equal(progress.value, undefined); assert.match(page.elements.get("usb-download-message").textContent, /—/);
  page.status.setup.usb_inference = "ready"; await page.poll();
  assert.equal(page.elements.get("usb-setup").hidden, true); assert.equal(progress.hidden, true); assert.equal(retry.disabled, true);
});

test("failed download translates reasons and retry starts a guarded bodyless request", async () => {
  const path = "/api/admin/setup/download", page = pageHarness({ holdPath: path });
  page.status.setup.usb_inference = "download_failed"; page.status.setup.download_error = "hash_mismatch";
  await page.poll(); const retry = page.elements.get("usb-download-retry");
  assert.equal(retry.disabled, false); assert.match(page.elements.get("usb-download-message").textContent, /取得に失敗.*検証に失敗/);
  const pending = retry.emit("click"); await retry.emit("click");
  assert.equal(retry.disabled, true); assert.equal(page.requests.filter(r => r.path === path).length, 1);
  const request = page.requests.find(r => r.path === path);
  assert.equal(request.options.method, "POST"); assert.equal(request.options.body, undefined);
  assert.equal(request.options.headers["X-Mocap-Admin"], "1");
  page.releaseHeld(); await pending;
  assert.equal(retry.disabled, true); assert.match(page.elements.get("usb-readiness").textContent, /ダウンロード中/);
  await page.poll(); assert.equal(page.elements.get("usb-download-message").classes.has("error"), false);
  page.status.setup.usb_inference = "download_failed"; page.status.setup.download_error = "<b>new reason</b>"; await page.poll();
  assert.match(page.elements.get("usb-download-message").textContent, /<b>new reason<\/b>/);
});

test("disabled auto download blocks retry and explains offline setup", async () => {
  const page = pageHarness(); page.status.setup.auto_download_models = false;
  await page.poll(); const retry = page.elements.get("usb-download-retry");
  assert.equal(retry.disabled, true);
  assert.match(page.elements.get("usb-download-message").textContent, /自動取得は無効.*オフライン.*auto_download_models/);
  await retry.emit("click"); assert.equal(page.requests.filter(r => r.path === "/api/admin/setup/download").length, 0);
  delete page.status.setup.auto_download_models; await page.poll(); assert.equal(retry.disabled, true);
});

test("download retry API failure stays visible and leaves retry available", async () => {
  const page = pageHarness({ failPath: "/api/admin/setup/download" }); await page.poll();
  const retry = page.elements.get("usb-download-retry"); await retry.emit("click");
  assert.equal(retry.disabled, false); assert.match(page.elements.get("action-message").textContent, /<b>品質ゲートに不合格<\/b>/);
});

test("hash steps, v2 data, one-second updates and always-reachable stop", async () => {
  const page = pageHarness(); await page.poll(); await page.settle();
  assert.equal(page.elements.get("welcome").hidden, true); assert.equal(page.elements.get("cameras").hidden, true);
  page.window.location.hash = "#calibration"; await page.window.emit("hashchange");
  assert.equal(page.elements.get("calibration").hidden, false); assert.equal(page.elements.get("welcome").hidden, true);
  assert.equal(page.elements.get("nav-calibration")["aria-current"], "step"); assert.equal(page.elements.get("step-heading").focused, true);
  page.window.location.hash = "#step-heading"; await page.window.emit("hashchange");
  assert.equal(page.elements.get("calibration").hidden, false);
  assert.match(page.elements.get("camera-table").textContent, /<b>camera<\/b>/);
  assert.match(page.elements.get("camera-table").textContent, /フォーカス固定不可/);
  assert.match(page.elements.get("camera-table").textContent, /正常.*1.4 px/);
  assert.match(page.elements.get("pending").textContent, /SAS: 012345/);
  assert.match(page.elements.get("devices").textContent, /18446744073709551615.*接続中/);
  assert.match(page.elements.get("tracker-table").textContent, /推定 \(Predicted\)/);
  assert.equal(page.elements.get("usb-setup").hidden, false);
  assert.match(page.elements.get("link-state").textContent, /接続済み/);
  await page.elements.get("emergency").emit("click"); await page.poll();
  const stop = page.requests.find(r => r.path === "/api/admin/output");
  assert.equal(stop.options.method, "POST"); assert.deepEqual(JSON.parse(stop.options.body), { enabled: false });
  assert.equal(page.elements.get("output-state").textContent, "出力: 停止中");
  assert.equal(page.elements.get("emergency").hidden, false);
  for (const { options } of page.requests) {
    assert.equal(options.headers["X-Mocap-Admin"], "1"); assert.equal(options.mode, "same-origin");
    assert.equal(options.cache, "no-store"); assert.equal(options.redirect, "error"); assert.equal(options.credentials, "same-origin");
  }
  assert.ok([...page.timers.values()].some(timer => timer.delay === 1000));
  page.document.hidden = true; await page.document.emit("visibilitychange"); assert.equal(page.timers.size, 0);
  assert.match(page.elements.get("connection").textContent, /状態更新を停止/);
  page.document.hidden = false; await page.document.emit("visibilitychange"); await page.poll(); assert.match(page.elements.get("connection").textContent, /接続中/);
});

test("pairing QR fetch is guarded, rendered only as a blob, and revoked on close", async () => {
  const page = pageHarness(); await page.poll(); await page.elements.get("pairing-open").emit("click"); await page.settle();
  const qr = page.requests.find(r => r.path.endsWith("qr.svg")); assert.equal(qr.options.headers.Accept, "image/svg+xml");
  assert.match(page.elements.get("pairing-qr").src, /^blob:asset-/); assert.equal(page.blobs[0].type, "image/svg+xml");
  assert.match(page.elements.get("pairing-state").textContent, /残り12[01]秒/);
  const url = page.elements.get("pairing-qr").src;
  await page.elements.get("pairing-qr").emit("load"); assert.equal(page.elements.get("qr-area").hidden, false);
  await page.elements.get("pairing-close").emit("click");
  assert.equal(page.elements.get("qr-area").hidden, true); assert.equal(page.elements.get("pairing-qr").src, undefined); assert.deepEqual(page.revoked, [url]);
});

test("a replaced, hidden or expired invite releases its blob", async () => {
  const page = pageHarness(); await page.poll();
  await page.elements.get("pairing-open").emit("click"); await page.settle(); const first = page.elements.get("pairing-qr").src;
  await page.elements.get("pairing-open").emit("click"); await page.settle(); const second = page.elements.get("pairing-qr").src;
  assert.notEqual(second, first); assert.deepEqual(page.revoked, [first]);
  page.document.hidden = true; await page.document.emit("visibilitychange"); assert.deepEqual(page.revoked, [first, second]);
  page.document.hidden = false; await page.document.emit("visibilitychange"); await page.poll(); await page.settle(); const third = page.elements.get("pairing-qr").src;
  page.expireInvite(); await page.poll(); assert.deepEqual(page.revoked, [first, second, third]); assert.equal(page.elements.get("pairing-qr").src, undefined);
});

test("late QR responses cannot restore a hidden or closed invitation", async () => {
  for (const close of [true, false]) {
    const page = pageHarness({ holdQr: true }); await page.poll(); await page.elements.get("pairing-open").emit("click");
    if (close) await page.elements.get("pairing-close").emit("click"); else { page.document.hidden = true; await page.document.emit("visibilitychange"); }
    page.releaseQr(); await page.settle(); assert.equal(page.elements.get("pairing-qr").src, undefined); assert.equal(page.blobs.length, 0);
    assert.equal(page.requests.find(r => r.path.endsWith("qr.svg")).options.signal.aborted, true);
  }
});

test("invite countdown expires its QR independently of status requests", async () => {
  const page = pageHarness(); await page.poll(); await page.elements.get("pairing-open").emit("click"); await page.settle();
  const url = page.elements.get("pairing-qr").src;
  const tick = [...page.timers].find(([, timer]) => timer.callback.name === "updateInvite");
  assert.ok(tick); page.advanceClock(121000); page.timers.delete(tick[0]); tick[1].callback();
  assert.equal(page.elements.get("pairing-qr").src, undefined); assert.deepEqual(page.revoked, [url]);
  assert.match(page.elements.get("pairing-state").textContent, /閉じています/);
});

test("QR and status failures stay visible as text with no alternate destination", async () => {
  const page = pageHarness({ qrError: true }); await page.poll(); await page.elements.get("pairing-open").emit("click"); await page.settle();
  assert.match(page.elements.get("qr-message").textContent, /QRを取得できません/); assert.equal(page.elements.get("pairing-qr").src, undefined);
  await page.poll(); await page.settle(); assert.equal(page.requests.filter(r => r.path.endsWith("qr.svg")).length, 1);
  const failed = pageHarness({ statusError: "<b>status unavailable</b>" }); await failed.poll();
  assert.match(failed.elements.get("connection").textContent, /更新失敗.*<b>status unavailable<\/b>/);
  assert.ok([...page.requests, ...failed.requests].every(r => r.path.startsWith("/api/admin/")));
});

test("hidden pages abort a pending status request and never reschedule", async () => {
  const page = pageHarness({ holdStatus: true }); const pending = page.poll();
  page.document.hidden = true; await page.document.emit("visibilitychange"); await pending;
  assert.equal(page.requests.find(r => r.path.endsWith("status")).options.signal.aborted, true); assert.equal(page.timers.size, 0);
});

test("USB preference, SAS approval/rejection and device revoke use v2 routes", async () => {
  const page = pageHarness(); page.status.setup.usb_inference = "ready"; await page.poll(); await page.settle();
  const usb = page.elements.get("usb-devices"); assert.equal(usb.querySelectorAll("select")[0].value, "1");
  await findButton(usb, "取得開始").emit("click");
  assert.match(usb.textContent, /確定モード: 1280 × 720 \/ 60 fps \/ NV12/);
  assert.deepEqual(JSON.parse(page.requests.find(r => r.path.endsWith("/usb/1/start")).options.body), { width: 1280, height: 720, fps: 60 });
  await findButton(usb, "取得停止・解放").emit("click");
  await findButton(page.elements.get("pending"), "両画面のSAS一致を確認・承認").emit("click");
  await findButton(page.elements.get("pending"), "拒否").emit("click");
  await findButton(page.elements.get("devices"), "端末を失効").emit("click");
  assert.ok(page.requests.some(r => r.path.endsWith("/pending-a/approve")));
  assert.ok(page.requests.some(r => r.path.endsWith("/pending-a/reject")));
  assert.equal(page.requests.find(r => r.path.endsWith("/devices/18446744073709551615")).options.method, "DELETE");
  page.pairing.pending[0].sas = "bad"; await page.poll(); assert.equal(findButton(page.elements.get("pending"), "両画面のSAS一致を確認・承認").disabled, true);
});

test("calibration progress, stable controls, readiness gates, finish quality and cancellation", async () => {
  const page = pageHarness(); await page.poll(); const cards = page.elements.get("calibration-cards");
  const world = findButton(cards, "床に置いて次へ"), finish = findButton(cards, "完了");
  assert.equal(world.disabled, true); assert.equal(finish.disabled, true);
  assert.match(cards.textContent, /推定用: 9 枚.*検証用: 3 枚.*傾きの広がり: 30.0 °/);
  assert.match(cards.textContent, /緑でないマス/);
  const grid = cards.children[1].children.find(c => c.className === "coverage-grid cols-2"); assert.equal(grid.children.length, 4);
  page.status.cameras[0].calibration.session.ready = true; await page.poll(); assert.equal(world, findButton(cards, "床に置いて次へ")); assert.equal(world.disabled, false);
  await world.emit("click"); await page.poll(); assert.equal(world.disabled, true); assert.equal(finish.disabled, true);
  page.status.cameras[0].calibration.session.ready = true; await page.poll(); assert.equal(finish.disabled, false);
  await finish.emit("click"); assert.match(page.elements.get("action-message").textContent, /校正を保存/); await page.poll();
  assert.match(cards.textContent, /中央値: 1.2 px.*p95: 2.4 px/);
  assert.equal(page.elements.get("badge-calibration").textContent, "完了");
  const start = findButton(cards, "校正を開始"); assert.equal(start.disabled, false); await start.emit("click");
  assert.deepEqual(JSON.parse(page.requests.find(r => r.path.endsWith("/session/start")).options.body), {});
});

test("failed calibration finish preserves the reason and busy controls reject double clicks", async () => {
  const path = "/api/admin/calibration/0%3A1/session/finish";
  const page = pageHarness({ holdPath: path, failPath: path });
  page.status.cameras[0].calibration.session.stage = "world"; page.status.cameras[0].calibration.session.ready = true;
  await page.poll(); const finish = findButton(page.elements.get("calibration-cards"), "完了");
  const pending = finish.emit("click"); assert.equal(finish.disabled, true); await finish.emit("click");
  assert.equal(page.requests.filter(r => r.path === path).length, 1); page.releaseHeld(); await pending;
  assert.match(page.elements.get("action-message").textContent, /<b>品質ゲートに不合格<\/b>/);
  assert.match(page.elements.get("calibration-cards").textContent, /失敗: <b>品質ゲートに不合格<\/b>/);
  await findButton(page.elements.get("calibration-cards"), "キャンセル").emit("click"); assert.ok(page.requests.some(r => r.path.endsWith("/session/cancel")));
});

test("optional intrinsic-only save and saved board floor override use guarded routes", async () => {
  const page = pageHarness(); await page.poll(); const cards = page.elements.get("calibration-cards");
  const intrinsic = findButton(cards, "内部校正だけ保存（VR校正に使う）"), floor = findButton(cards, "このカメラの床ボードを使う");
  assert.equal(intrinsic.disabled, true); assert.equal(floor.disabled, true);
  page.status.cameras[0].calibration.session.ready = true; await page.poll();
  assert.equal(intrinsic.disabled, false); await intrinsic.emit("click");
  const saved = page.requests.find(r => r.path === "/api/admin/calibration/0%3A1/session/intrinsic/finish");
  assert.equal(saved.options.method, "POST"); assert.equal(saved.options.body, undefined);
  assert.match(page.elements.get("action-message").textContent, /内部校正を保存/);
  page.status.cameras[0].calibration = { state: "valid", session: null };
  page.status.vr_calibration.phase = "accepted"; await page.poll();
  assert.equal(floor.disabled, false); await floor.emit("click");
  const override = page.requests.find(r => r.path === "/api/admin/floor/board");
  assert.equal(override.options.method, "POST"); assert.deepEqual(JSON.parse(override.options.body), { key: "0:1" });
  assert.equal(override.options.headers["X-Mocap-Admin"], "1");
});

test("automatic alignment failure shows its reason and allows restart or cancellation", async () => {
  const page = pageHarness();
  page.status.alignment = { state: "invalid", method: "auto", progress: null,
    error: "収集が終了しました。もう一度開始してください <b>" };
  await page.poll();
  assert.match(page.elements.get("auto-hint").textContent, /失敗: 収集が終了しました.*<b>/);
  assert.equal(page.elements.get("auto-start").disabled, false);
  assert.equal(page.elements.get("contact-start").disabled, false);
  assert.equal(page.elements.get("auto-finish").disabled, true);
  assert.equal(page.elements.get("auto-cancel").disabled, false);
  await page.elements.get("auto-start").emit("click");
  assert.ok(page.requests.some(r => r.path === "/api/admin/alignment/auto/start"));
});

test("board definition and printable blob use admin guards and release on changes and hide", async () => {
  const page = pageHarness(); await page.poll();
  page.formValues.set("board-form", { board_id: "measured", squares_x: "7", squares_y: "5", square_m: ".039", marker_m: ".029" });
  await page.elements.get("board-form").emit("submit", { preventDefault() {} });
  const update = page.requests.find(r => r.path === "/api/admin/calibration/board"); assert.equal(update.options.method, "PUT"); assert.equal(JSON.parse(update.options.body).square_m, .039);
  await page.elements.get("board-download").emit("click"); const url = page.elements.get("board-print").href;
  assert.match(url, /^blob:/); assert.equal(page.elements.get("board-print").hidden, false);
  const download = page.requests.find(r => r.path.endsWith("board.svg")); assert.equal(download.options.headers["X-Mocap-Admin"], "1");
  await page.elements.get("board-form").emit("input"); assert.deepEqual(page.revoked, [url]); assert.equal(page.elements.get("board-print").href, undefined);
  await page.elements.get("board-download").emit("click"); const second = page.elements.get("board-print").href;
  page.document.hidden = true; await page.document.emit("visibilitychange"); assert.deepEqual(page.revoked, [url, second]);
});

test("automatic alignment gates finish and translates live hints; contact points are separate", async () => {
  const page = pageHarness(); await page.poll(); await page.elements.get("auto-start").emit("click"); await page.poll();
  assert.match(page.elements.get("auto-progress").textContent, /420.*70.0 %/); assert.match(page.elements.get("auto-hint").textContent, /両手を上げ/);
  assert.equal(page.elements.get("auto-finish").disabled, true); assert.equal(page.elements.get("contact-start").disabled, true);
  page.status.alignment.progress.ready = true; await page.poll(); assert.equal(page.elements.get("auto-finish").disabled, false);
  await page.elements.get("auto-finish").emit("click"); await page.poll(); assert.equal(page.elements.get("badge-alignment").textContent, "完了");
  page.formValues.set("alignment-form", { tip_x: "0", tip_y: "0", tip_z: ".1", points: "p1 0 0 0\np2 .2 0 0\np3 0 .2 0\np4 .2 .2 0", validation_ids: "p4" });
  await page.elements.get("alignment-form").emit("submit", { preventDefault() {} }); await page.poll();
  const sample = buttons(page.elements.get("sample-points"))[1]; assert.equal(sample.disabled, false); await sample.emit("click");
  assert.deepEqual(JSON.parse(page.requests.find(r => r.path.endsWith("/alignment/sample")).options.body), { point_id: "p1", hand: "right" });
  assert.match(sample.textContent, /\(1\)/); await page.elements.get("contact-cancel").emit("click"); assert.equal(buttons(page.elements.get("sample-points")).length, 0);
});

test("server contact progress restores points, validation and hand counts after reload", async () => {
  const page = pageHarness();
  page.status.alignment = { state: "collecting", method: "contact", progress: { ready: false, points: [
    { id: "saved-point", board_xyz_m: [0, .2, 0], validation: true, samples_left: 2, samples_right: 0 },
  ] } };
  await page.poll();
  const points = page.elements.get("sample-points");
  assert.match(points.textContent, /saved-point.*検証点/); assert.match(points.textContent, /左手: 2 回.*右手: 0 回/);
  assert.equal(page.elements.get("contact-reload").hidden, true);
  assert.equal(page.elements.get("alignment-finish").disabled, true);
  const record = buttons(points)[1]; await record.emit("click");
  const req = page.requests.find(r => r.path.endsWith("/alignment/sample"));
  assert.deepEqual(JSON.parse(req.options.body), { point_id: "saved-point", hand: "right" });
  page.status.alignment.progress.points[0].samples_right = 3; page.status.alignment.progress.ready = true; await page.poll();
  assert.equal(record, buttons(points)[1]); assert.match(record.textContent, /\(3\)/);
  assert.equal(page.elements.get("alignment-finish").disabled, false);
  page.status.alignment = { state: "invalid", method: "contact", progress: page.status.alignment.progress, error: "再試行してください" }; await page.poll();
  assert.equal(record.disabled, true); assert.equal(page.elements.get("contact-cancel").disabled, false);
});

test("next action, paths and placement update with state while unavailable stays neutral", async () => {
  const page = pageHarness(); page.status.privacy = { authenticated_peers: [{ device_id: "18446744073709551615", path: "direct" }] };
  page.status.placement = { state: "insufficient", hints: [{ code: "SectorUncovered", sector: "back_right", joints: ["LeftFoot", "RightFoot"] }] };
  await page.poll();
  assert.match(page.elements.get("next-message").textContent, /スマホの番号/);
  assert.match(page.elements.get("devices").textContent, /接続中.*LAN直接/);
  assert.match(page.elements.get("placement-hints").textContent, /右後方から両足/);
  page.status.placement = { state: "unavailable", hints: [{ code: "NoView" }] }; await page.poll();
  assert.match(page.elements.get("placement-hints").textContent, /まだありません/);
  page.status.privacy.authenticated_peers[0].path = "unknown"; await page.poll();
  assert.match(page.elements.get("devices").textContent, /経路不明/);
  page.window.location.hash = "#calibration"; await page.window.emit("hashchange");
  assert.match(page.elements.get("step-reason").textContent, /校正が必要なカメラ.*<b>camera<\/b>/);
  const failed = pageHarness({ statusError: "not available" }); await failed.poll();
  assert.match(failed.elements.get("next-message").textContent, /PCとの接続/);
});

test("USB capture controls follow camera index, readiness and confirmed start response", async () => {
  const page = pageHarness(); page.status.setup.usb_inference = "ready"; page.status.cameras[0].index = 1;
  await page.poll(); await page.settle();
  const root = page.elements.get("usb-devices"), start = findButton(root, "取得開始"), stop = findButton(root, "取得停止・解放");
  assert.equal(start.disabled, true); assert.equal(stop.disabled, false); assert.match(root.textContent, /撮影中.*校正中/);
  page.status.cameras[0].state = "Disconnected"; await page.poll(); assert.equal(start.disabled, false); assert.equal(stop.disabled, true);
  page.status.setup.usb_inference = "downloading"; await page.poll(); assert.equal(start.disabled, true);
  page.status.setup.usb_inference = "ready"; page.status.output_enabled = false; await page.poll(); assert.equal(start.disabled, true);
});

test("body choice shows camera hints and failed gates, and allows only passed adoption", async () => {
  const page=pageHarness(); await page.poll();
  page.status.cameras.push({...page.status.cameras[0],key:"0:2",label:"second"});
  await page.elements.get("choose-body").emit("click"); await page.poll();
  assert.equal(page.elements.get("body-calibration-panel").hidden,false);
  assert.equal(page.elements.get("vr-calibration-panel").hidden,true);
  page.elements.get("body-height").value="NaN"; await page.elements.get("body-start").emit("click");
  assert.match(page.elements.get("action-message").textContent,/90〜230/);
  assert.equal(page.requests.filter(r=>r.path==="/api/admin/body-calibration/start").length,0);
  page.status.body_calibration={phase:"failed",elapsed_s:32,progress:[{key:"0:1",hint:"SwingArms",frames:300,usable_frames:280,duration_s:30,coverage_percent:25}],
    result:{passed:false,failed_gates:["FloorUnobservable","TimeUnobservable","<img>"],cameras:[]}};
  await page.poll();
  assert.match(page.elements.get("body-calibration-cameras").textContent,/腕を大きく/);
  const counts = page.elements.get("body-calibration-cameras").querySelectorAll("details")[0];
  assert.match(counts.textContent, /有効な観測.*280/);
  assert.match(page.elements.get("body-calibration-errors").textContent,/床と体の高さ/);
  assert.match(page.elements.get("body-calibration-errors").textContent,/カメラ間の時刻差/);
  assert.doesNotMatch(page.elements.get("body-calibration-errors").textContent,/<img>/);
  assert.equal(page.elements.get("body-accept").disabled,true);
  page.status.body_calibration.phase="done"; page.status.body_calibration.result.passed=true;
  await page.poll(); assert.equal(page.elements.get("body-accept").disabled,false);
  await page.elements.get("body-accept").emit("click"); await page.settle();
  const call=page.requests.find(r=>r.path==="/api/admin/body-calibration/accept");
  assert.equal(call.options.method,"POST"); assert.equal(call.options.headers["X-Mocap-Admin"],"1");
});
