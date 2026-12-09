#!/usr/bin/env node
// Static privacy / publication audit. This is a guard rail, not proof that nothing is sent:
// network-level audits (WAN on/off, DNS, IPv6, VPN) are still required, see specs/privacy.md.
import { execFileSync } from 'node:child_process';
import { createHash } from 'node:crypto';
import { existsSync, readFileSync, readdirSync, statSync } from 'node:fs';
import { join, extname, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

const root = resolve(fileURLToPath(new URL('..', import.meta.url)));

// Files that will be published: tracked + untracked-but-not-ignored.
const files = execFileSync('git', ['-c', `safe.directory=${root.replaceAll('\\', '/')}`, 'ls-files', '--cached', '--others', '--exclude-standard'], {
  cwd: root,
  encoding: 'utf8',
})
  .split('\n')
  .filter(Boolean);

const CODE_EXT = new Set(['.rs', '.ts', '.tsx', '.js', '.mjs', '.html', '.json', '.toml', '.proto', '.css', '.yaml', '.yml']);
const DOC_EXT = new Set(['.md']);
const SKIP = [/^apps\/mobile-web\/package-lock\.json$/, /^tools\/ui-vendor\/package-lock\.json$/, /^Cargo\.lock$/, /^crates\/protocol\/golden\//, /^scripts\/privacy-audit\.mjs$/];
// Test code may use documentation-range URLs and rejected example values.
const TEST_FILE = /(\.test\.ts$|_tests?\.rs$|\/tests?\/|\/tests?\.rs$)/;
// Comments may cite documentation.
const COMMENT_LINE = /^\s*(\/\/|\*|#|<!--)/;

// URLs allowed in runtime code (neutral / local only).
const CODE_URL_OK = [
  /^wss?:\/\/(localhost|127\.0\.0\.1|\[::1\]|example\.(com|org|net)|(?:192\.0\.2|198\.51\.100|203\.0\.113)\.)/,
  /^https?:\/\/(localhost|127\.0\.0\.1|\[::1\])/,
  /^https?:\/\/(www\.)?example\.(com|org|net)/,
  /^https?:\/\/(192\.0\.2|198\.51\.100|203\.0\.113)\./,
  /^https?:\/\/(\$\{|\{)/, // template / format strings building same-origin URLs
  /^https:\/\/json-schema\.org\//, // JSON Schema $schema identifier (not fetched)
  /^https:\/\/github\.com\/tik-choco-lab\//, // own project links in comments
  /^http:\/\/www\.w3\.org\//, // XML namespaces (SVG)
];

// Reviewed acquisition exception: exact files only, in the shared pinned table only.
// Keep independent of artifacts.json so changing that table cannot silently widen this audit.
const USB_ARTIFACT_URLS = new Set([
  'https://www.nuget.org/api/v2/package/Microsoft.ML.OnnxRuntime.DirectML/1.24.2',
  'https://www.nuget.org/api/v2/package/Microsoft.AI.DirectML/1.15.4',
  'https://globalcdn.nuget.org/packages/microsoft.ml.onnxruntime.directml.1.24.2.nupkg?packageVersion=1.24.2',
  'https://globalcdn.nuget.org/packages/microsoft.ml.onnxruntime.directml.1.24.2.nupkg',
  'https://globalcdn.nuget.org/packages/microsoft.ai.directml.1.15.4.nupkg?packageVersion=1.15.4',
  'https://globalcdn.nuget.org/packages/microsoft.ai.directml.1.15.4.nupkg',
  'https://download.openmmlab.com/mmpose/v1/projects/rtmposev1/onnx_sdk/yolox_tiny_8xb8-300e_humanart-6f3252f9.zip',
  'https://download.openmmlab.com/mmpose/v1/projects/rtmw/onnx_sdk/rtmw-dw-l-m_simcc-cocktail14_270e-256x192_20231122.zip',
  'https://download.openmmlab.com/mmpose/v1/projects/rtmposev1/onnx_sdk/rtmpose-m_simcc-hand5_pt-aic-coco_210e-256x256-74fb594_20230320.zip',
]);

const rules = [
  { name: 'public STUN/TURN url', re: /\b(stuns?|turns?):(?!(www\.)?example\.(com|org|net)\b)[a-z0-9.-]+/i },
  { name: 'audio capture enabled', re: /audio\s*:\s*true/ },
  { name: 'recording API', re: /\bnew\s+MediaRecorder\s*\(/ },
  { name: 'private key material', re: /-----BEGIN [A-Z ]*PRIVATE KEY-----/ },
  { name: 'local user path', re: /[A-Za-z]:\\Users\\[^\\\s"']+/ },
  { name: 'analytics/crash SDK', re: /\b(sentry|bugsnag|google-analytics|gtag\(|firebase|amplitude|mixpanel|posthog)\b/i },
];

const problems = [];
// User-clicked download link on the static desktop setup page (never fetched by the app).
const RELEASES_URL = 'https://github.com/tik-choco/tc-mocap/releases';
// The pinned vendor wasm contains unused default STUN and legacy signaling strings.
// Exception is ONLY this exact package binary, never application code or other assets.
// Runtime tests and the source check below require iceServers: [] + get_config verification.
const MIST_WASM_SHA256 = 'f78bee8a8034b45ddce222847291faf7973952dc1135b905e30a73d5df6b588a';
const MIST_DEFAULT_STUN = ['stun:stun.l.google.com:19302', 'stun:stun.cloudflare.com:3478', 'stun:stun.miwifi.com:3478'];
const MIST_INERT_URLS = ['https://docs.rs/getrandom#nodejs-es-module-support', 'wss://rtc.tik-choco.com/signaling',
  'ws://wss://']; // Adjacent protocol-prefix matcher strings.
const VISION_WASM_INERT_URLS = ['http://go/lsc_proto3_utf8', 'http://goto/weakfields',
  'https://github.com/opencv/opencv/issues/16739', 'https://www.tensorflow.org/lite/guide/ops_custom',
  'https://www.tensorflow.org/lite/guide/ops_select'];
const mistSource = readFileSync(join(root, 'apps/mobile-web/src/transport/mist.ts'), 'utf8');
if (!/iceServers:\s*\[\]/.test(mistSource) || !/verifyConfig\(get_config\(\)\)/.test(mistSource) ||
    /\b(?:storage_[a-z_]+|(?:register|publish|unpublish|remove)_local_track)\s*\(/.test(mistSource) ||
    /send_message_in_room\([^,]+,\s*["']\s*["']/.test(mistSource)) problems.push('PWA mistlib policy/configuration guard missing');
for (const f of files) {
  if (SKIP.some((r) => r.test(f))) continue;
  const ext = extname(f);
  const isCode = CODE_EXT.has(ext);
  if (!isCode && !DOC_EXT.has(ext)) continue;
  const path = join(root, f);
  if (!existsSync(path) || statSync(path).size > 2_000_000) continue;
  const lines = readFileSync(path, 'utf8').split('\n');
  const isTest = TEST_FILE.test(f);
  const rustTests = ext === '.rs' ? lines.findIndex((line, i) => /^#\[cfg\(test\)\]/.test(line) && /^mod tests\s*\{/.test(lines[i + 1] ?? '')) : -1;
  const rustTestsEnd = rustTests >= 0 ? lines.findIndex((line, i) => i > rustTests && /^\}/.test(line)) : -1;
  lines.forEach((line, i) => {
    const testLine = isTest || (rustTests >= 0 && i > rustTests && i < rustTestsEnd);
    if (f !== 'models/artifacts.json' && line.includes('privacy-audit: allow')) return; // reviewed exception, keep rare
    for (const r of rules) {
      if (testLine && r.name === 'public STUN/TURN url') continue;
      if (r.re.test(line)) problems.push(`${f}:${i + 1}: ${r.name}`);
    }
    if (isCode && !testLine && !COMMENT_LINE.test(line)) {
      for (const m of line.matchAll(/(?:https?|wss?):\/\/[^\s"'`)<>]+/g)) {
        const signaling = f.startsWith('apps/mobile-web/') && ['https://data.tik-choco.com', 'https://data.tik-choco.com/server/relays.json'].includes(m[0]);
        const modelBuild = (f === 'apps/mobile-web/scripts/fetch-pose-model.mjs' && m[0] === 'https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_lite/float16/1/pose_landmarker_lite.task') ||
          (f === 'apps/mobile-web/scripts/fetch-hand-model.mjs' && m[0] === 'https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task');
        // VRM 1.0 default license identifier string inside the vendored three-vrm bundle (never fetched).
        const vrmInert = f === 'apps/desktop/ui/vendor/vrm-runtime.js' && m[0] === 'https://vrm.dev/licenses/1.0/';
        const staticHost = f === 'apps/desktop/src/config.rs' && m[0] === 'https://tik-choco.github.io/tc-mocap/';
        const releases = f === 'apps/mobile-web/public/desktop-setup.html' && m[0] === RELEASES_URL;
        const usbArtifact = f === 'models/artifacts.json' && USB_ARTIFACT_URLS.has(m[0]);
        if ((f === 'models/artifacts.json' && !usbArtifact) ||
            (!signaling && !modelBuild && !staticHost && !releases && !vrmInert && !usbArtifact && !CODE_URL_OK.some((ok) => ok.test(m[0])))) {
          problems.push(`${f}:${i + 1}: external URL in code: ${m[0]}`);
        }
      }
    }
  });
}

// Built PWA output. Third-party bundles contain URLs in comments/error strings (emscripten
// glue), so here we fail only on known tracking/cloud endpoints and on URLs used as request
// targets (`url:"https://..."`, `fetch("https://...")`); other URLs are listed for review.
const dist = join(root, 'apps', 'mobile-web', 'dist');
const DIST_DENY = /((?<!type\.)googleapis\.com|google-analytics|googletagmanager|doubleclick|firebase|sentry\.io|segment\.io|amplitude|mixpanel)/i;
const DIST_REQUEST = /(url\s*:\s*|fetch\(\s*|open\(\s*"[A-Z]+"\s*,\s*|new WebSocket\(\s*|new EventSource\(\s*)["'`]https?:\/\//;
const LOOPBACK_CSP_SOURCES = new Set(['ws://localhost:*', 'ws://127.0.0.1:*', 'ws://[::1]:*']);
// Reviewed inert comments/error examples shipped by the pinned MediaPipe Emscripten
// loader. Exact literals only; request-target checks still run on these files.
const VISION_INERT_URLS = new Set([
  'http://en.wikipedia.org/wiki/UTF-8#Description',
  'http://kripken.github.io/emscripten-site/docs/api_reference/preamble.js.html',
  'http://pubs.opengroup.org/onlinepubs/009695399/functions/tzset.html',
  'http://server.com:4324:12', 'http://unicode.org/faq/utf_bom.html#utf16-3',
  'https://bugzil.la/1328882',
  'https://developer.mozilla.org/en-US/docs/Web/API/Element/requestFullscreen',
  'https://developer.mozilla.org/en-US/docs/Web/JavaScript/Reference/Global_Objects/Date/getTimezoneOffset',
  'https://github.com/emscripten-core/emscripten/issues/13295.',
  'https://github.com/emscripten-core/emscripten/issues/23697',
  'https://github.com/emscripten-core/emscripten/pull/8236',
  'https://github.com/github/fetch/pull/92#issuecomment-140665932',
  'https://github.com/google/closure-compiler/issues/3193,',
  'https://github.com/google/closure-compiler/pull/3913):',
  'https://github.com/libsdl-org/SDL/pull/6304',
  'https://github.com/nodejs/help/issues/2136#issuecomment-523649904',
  'https://tools.ietf.org/html/rfc3629', 'https://webkit.org/b/222758',
  'https://www.ietf.org/rfc/rfc2279.txt',
  'https://www.khronos.org/registry/webgl/specs/latest/2.0/#5.15',
]);
if (existsSync(dist)) {
  const walk = (d) => readdirSync(d).flatMap((n) => (statSync(join(d, n)).isDirectory() ? walk(join(d, n)) : [join(d, n)]));
  const seen = new Set();
  for (const p of walk(dist)) {
    if (extname(p) === '.wasm') {
      const bytes = readFileSync(p);
      let literals = bytes.toString('latin1');
      if (/[/\\]mistlib_wasm_bg-[^/\\]+\.wasm$/.test(p)) {
        if (createHash('sha256').update(bytes).digest('hex') !== MIST_WASM_SHA256) problems.push('dist: mistlib wasm changed; review default endpoint exception');
        else for (const exact of [...MIST_DEFAULT_STUN, ...MIST_INERT_URLS, 'https://data.tik-choco.com/server/relays.json']) literals = literals.replaceAll(exact, '');
      }
      if (/[/\\]wasm[/\\]vision_[a-z_]+\.wasm$/.test(p)) for (const exact of VISION_WASM_INERT_URLS) literals = literals.replaceAll(exact, '');
      if (/\b(?:stuns?|turns?):[a-z0-9.-]+/i.test(literals)) problems.push(`dist ${p.slice(root.length)}: public STUN/TURN URL in wasm`);
      if (/\b(?:https?|wss?):\/\/[a-z0-9.-]+[/:]/i.test(literals)) problems.push(`dist ${p.slice(root.length)}: unreviewed external URL in wasm`);
      continue;
    }
    if (!['.js', '.html', '.css', '.webmanifest', '.json'].includes(extname(p))) continue;
    const text = readFileSync(p, 'utf8');
    const rel = p.slice(root.length);
    if (DIST_DENY.test(text)) problems.push(`dist ${rel}: references a tracking/cloud endpoint (${text.match(DIST_DENY)[0]})`);
    const withoutSignaling = text.replaceAll('https://data.tik-choco.com/server/relays.json', '').replaceAll('https://data.tik-choco.com', '');
    if (DIST_REQUEST.test(withoutSignaling)) problems.push(`dist ${rel}: request to an absolute URL`);
    if (/\b(?:stuns?|turns?):[a-z0-9.-]+/i.test(text)) problems.push(`dist ${rel}: public STUN/TURN URL`);
    for (const match of text.matchAll(/(?:https?|wss?):\/\/[^\s"'`<>\\]+/g)) {
      const url = match[0];
      const inertVision = /[/\\]wasm[/\\]vision_[a-z_]+\.js$/.test(p) && VISION_INERT_URLS.has(url);
      const loopbackCsp = p === join(dist, 'index.html') &&
        LOOPBACK_CSP_SOURCES.has(url.replace(/;$/, ''));
      const releases = p === join(dist, 'desktop-setup.html') && url === RELEASES_URL;
      if (!releases && url !== 'https://data.tik-choco.com' && url !== 'https://data.tik-choco.com/server/relays.json' && !inertVision && !loopbackCsp) {
        problems.push(`dist ${rel}: unreviewed external URL literal: ${url}`);
      }
    }
    for (const m of text.matchAll(/https?:\/\/[a-z0-9.-]+\.[a-z]{2,}/gi)) seen.add(m[0]);
  }
  if (process.argv.includes('--verbose')) console.log('dist URL literals (review):', [...seen].sort().join(' '));
}

if (problems.length) {
  console.error(`privacy-audit: ${problems.length} finding(s)`);
  for (const p of problems) console.error('  ' + p);
  process.exit(1);
}
console.log(`privacy-audit: OK (${files.length} files scanned${existsSync(dist) ? ' + dist' : ''})`);
