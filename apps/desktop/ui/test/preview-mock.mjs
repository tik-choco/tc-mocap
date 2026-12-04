import { createServer } from "node:http";
import { readFile } from "node:fs/promises";
import { previewFixture, provisionalFixture } from "./preview-fixture.mjs";

// Loopback-only synthetic UI fixture server. No camera, VR, OSC or remote calls.
const port = Number(process.argv[2] || 17643), scene = process.argv[3] || "board_floor";
let world = ["none", "vr", "board_floor"].includes(scene) ? scene : "board_floor";
const files = { "/": ["index.html", "text/html"], "/app.js": ["app.js", "text/javascript"],
  "/copy.js": ["copy.js", "text/javascript"], "/format.js": ["format.js", "text/javascript"], "/preview.js": ["preview.js", "text/javascript"],
  "/view3d.js": ["view3d.js", "text/javascript"], "/style.css": ["style.css", "text/css"],
  "/avatar.js": ["avatar.js", "text/javascript"], "/retarget.js": ["retarget.js", "text/javascript"],
  "/vendor/vrm-runtime.js": ["vendor/vrm-runtime.js", "text/javascript"] };
const server = createServer(async (req, res) => {
  const path = req.url.split("?")[0];
  res.setHeader("Cache-Control", "no-store"); res.setHeader("X-Content-Type-Options", "nosniff");
  const json = (value, code = 200) => { res.writeHead(code, { "Content-Type": "application/json" }); res.end(JSON.stringify(value)); };
  if (path.startsWith("/api/admin/") && req.headers["x-mocap-admin"] !== "1") return json({ message: "管理ヘッダーが必要です。" }, 403);
  if (path === "/api/admin/preview") {
    if (scene === "unsupported") return json({ message: "未対応" }, 404);
    const value = scene === "provisional" ? provisionalFixture() : previewFixture({ world, partial:scene === "partial" });
    if (scene === "empty") { value.joints = []; value.cameras = []; value.views = []; value.trackers = []; value.truth = null; value.age_ms = null; value.world = "none"; }
    if (scene === "stale") value.age_ms = 1500;
    return json(value);
  }
  if (path === "/api/admin/status") return json({ app_version: "preview-fixture", demo: true, output_enabled: false,
    cameras: previewFixture({ world }).cameras.map(camera => ({ ...camera, source: "synthetic", calibration: { state: world === "none" ? "none" : "valid" } })),
    setup: { usb_inference: "ready" }, osc: { sending: false, disabled_reason: "demo" }, link: { signaling: "offline", room_joined: false },
    trackers: [], vr_input: {}, alignment: { state: "none" }, vr_calibration: { phase: "idle", progress: [] }, floor: { state: "pending" }, vr_space: { state: "pending" } });
  if (path === "/api/admin/state") return json({ pairing_open: false, pending: [], devices: [] });
  if (path === "/api/admin/usb/devices") return json([]);
  if (path === "/api/admin/demo/calibrate" && req.method === "POST") { world = "board_floor"; return json({ ok: true }); }
  if (path.startsWith("/api/admin/")) return json({ message: "モックの対象外です。" }, 404);
  const asset = Object.hasOwn(files, path) ? files[path] : null;
  if (!asset) { res.writeHead(404); return res.end(); }
  try { const body = await readFile(new URL(`../${asset[0]}`, import.meta.url)); res.writeHead(200, { "Content-Type": `${asset[1]}; charset=utf-8` }); res.end(body); }
  catch { res.writeHead(500); res.end(); }
});
server.listen(port, "127.0.0.1", () => console.log(`Preview fixture listening on loopback port ${port} (${scene}).`));
