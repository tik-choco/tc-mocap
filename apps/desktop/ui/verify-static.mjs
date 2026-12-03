import { readdir, readFile } from "node:fs/promises";
import { fileURLToPath } from "node:url";
import { createHash } from "node:crypto";

const csp = "default-src 'self'; script-src 'self'; style-src 'self'; img-src 'self' blob:; object-src 'none'; base-uri 'none'";

/** Inspect UI sources for remote assets, unsafe rendering and missing guards. */
export async function verifyStatic(root = new URL("./", import.meta.url)) {
  let count = 0;
  async function walk(directory) {
    for (const entry of await readdir(directory, { withFileTypes: true })) {
      const path = new URL(entry.name + (entry.isDirectory() ? "/" : ""), directory);
      if (entry.isDirectory()) { await walk(path); continue; }
      const source = await readFile(path, "utf8"), failures = [];
      if (directory.pathname.endsWith("/vendor/")) {
        // Reviewed, reproducible bundle: third-party source contains documentation URLs.
        if (entry.name !== "vrm-runtime.js" || createHash("sha256").update(source).digest("hex") !== "a8b47b532434200f30353bb4afbd55d4abbac72ca098d5a20b686dde96514375")
          throw new Error("vendor bundle differs; rebuild and review before updating the pinned digest");
        count++; continue;
      }
      if (/https?:[/][/]|["']\/\//i.test(source)) failures.push("absolute web URL literal");
      if (/\bstyle\s*=/i.test(source)) failures.push("inline style attribute");
      if (/\bon[a-z]+\s*=/i.test(source)) failures.push("inline event handler");
      for (const match of source.matchAll(/<script\b([^>]*)>([\s\S]*?)<\/script\s*>/gi)) {
        if (match[2].trim() || !/\bsrc\s*=/.test(match[1])) failures.push("inline script");
      }
      if (/\binnerHTML\b|\bouterHTML\b|\binsertAdjacentHTML\b/.test(source)) failures.push("HTML string rendering");
      if (entry.name.endsWith(".js")) {
        for (const match of source.matchAll(/\bfrom\s*["']([^"']+)["']/g)) if (!/^\.\/(?!\/)/.test(match[1])) failures.push("nonlocal module import");
        const dynamic = [...source.matchAll(/\bimport\s*\(([^)]+)\)/g)];
        for (const match of dynamic) if (entry.name !== "avatar.js" || !/^["']\.\/vendor\/vrm-runtime\.js["']$/.test(match[1].trim())) failures.push("unapproved dynamic import");
      }
      if (entry.name === "index.html") {
        if (!source.includes(`content="${csp}"`)) failures.push("CSP does not match the required policy");
        if (/\btype=["']importmap["']/.test(source)) failures.push("import map");
        for (const match of source.matchAll(/\b(?:src|href)="([^"]+)"/g)) {
          if (!/^(?:\/(?!\/)|#)/.test(match[1])) failures.push("nonlocal asset or link");
        }
        if (!source.includes('aria-live="polite"') || !source.includes('id="emergency"')) failures.push("missing accessible results or emergency stop");
        for (const id of ["usb-download-message", "usb-download-progress", "usb-download-retry", "next-action", "next-message", "next-action-link", "step-reason", "placement-hints", "contact-reload"]) {
          if (!source.includes(`id="${id}"`)) failures.push("missing download status or retry control");
        }
        if (!source.includes("nuget.org / download.openmmlab.com") || !source.includes("学習データの利用条件は未検証")) failures.push("missing download notice");
        if (source.includes("install-usb-models.mjs") || source.includes("--accept-terms")) failures.push("manual setup required in the UI");
        for (const id of ["nav-vr-calibration", "vr-calibration-primary", "vr-calibration-cancel", "vr-calibration-cameras", "vr-calibration-result", "vr-calibration-confidence", "vr-calibration-errors", "vr-floor-state", "vr-space-state", "floor-form"])
          if (!source.includes(`id="${id}"`)) failures.push("missing VR calibration flow control");
        if (!source.includes("① カメラを追加") || !source.includes("② 校正方法を選ぶ") || !source.includes("③ 追跡")) failures.push("missing three-step default flow");
        for (const id of ["choose-vr", "choose-body", "body-height", "body-start", "body-finish", "body-accept", "body-cancel", "body-calibration-errors"]) if (!source.includes(`id="${id}"`)) failures.push("missing body calibration control");
        if (!source.includes('<details id="optional-board">') || !source.includes("精度を上げる（任意）: ボードを使う")) failures.push("board upgrade must be optional and collapsed");
        for (const id of ["nav-preview", "preview", "preview-canvas", "preview-summary", "preview-state", "preview-views", "demo-banner", "demo-calibrate"])
          if (!source.includes(`id="${id}"`)) failures.push("missing preview or demo control");
        if (!/id="preview-canvas"[^>]*tabindex="0"[^>]*aria-label=/.test(source)) failures.push("preview canvas must be keyboard accessible");
        for (const id of ["avatar-file", "avatar-delete", "avatar-info", "avatar-status", "avatar-skeleton", "avatar-vrm", "avatar-view", "avatar-overlay", "avatar-mirror"])
          if (!source.includes(`id="${id}"`)) failures.push("missing avatar control");
      }
      if (entry.name === "preview.js") {
        if (/\bfetch\(/.test(source)) failures.push("preview must use the guarded request helper");
        if (!source.includes('request("/api/admin/preview", "GET", undefined, own.signal)')) failures.push("missing abortable preview request");
        if (!source.includes('doc.addEventListener("visibilitychange", sync)')) failures.push("missing hidden-page preview pause");
      }
      if (entry.name === "avatar.js") {
        if (/\bfetch\(/.test(source)) failures.push("avatar must use guarded request helpers");
        if (!source.includes("import('./vendor/vrm-runtime.js')")) failures.push("missing lazy VRM runtime");
        if (!source.includes("setURLModifier") || !source.includes("inspectAvatarBytes(bytes)")) failures.push("missing embedded resource checks");
      }
      if (entry.name === "app.js") {
        if (/\bserviceWorker\b|self\.addEventListener/.test(source)) failures.push("admin service worker");
        if (!/URL\.createObjectURL\(blob\)/.test(source)
          || !/URL\.revokeObjectURL\(state\.qrUrl\)/.test(source)
          || !/URL\.revokeObjectURL\(state\.boardUrl\)/.test(source)) failures.push("missing SVG blob lifecycle");
        if (!/headers:\s*\{\s*"X-Mocap-Admin":\s*"1"/.test(source)) failures.push("missing admin fetch guard");
        if ((source.match(/\bfetch\(/g) ?? []).length !== 1) failures.push("fetch must use the guarded helper");
        if (!source.includes('svgBlob("/api/admin/pairing/qr.svg"') || !source.includes('svgBlob("/api/admin/calibration/board.svg"')) failures.push("missing guarded SVG paths");
        if (!source.includes('request("/api/admin/setup/download", "POST")')) failures.push("missing guarded download retry");
        if (/\.(?:src|href)\s*=\s*[`'"]\/api\/admin\//.test(source)) failures.push("unguarded image or download request");
        if (/\b(?:ca_url|ca_fingerprint|server_fp|server_fingerprint|confirmation_code)\b|\bserver\./.test(source)) failures.push("retired API field");
      }
      if (failures.length) throw new Error(`${entry.name}: ${failures.join(", ")}`);
      count++;
    }
  }
  await walk(root);
  return count;
}

if (process.argv[1] === fileURLToPath(import.meta.url)) console.log(`Static checks passed (${await verifyStatic()} files).`);
