import './style.css';
import { copy, detectLanguage, languages, localize, type CopyKey, type Language } from './ui/copy';
import type { CalibrationFeedback } from './gen/mocap/v1/mocap_pb';
import { installNetworkGuard } from './privacy';
import { takeInvite } from './pairing/pair';
import { parseInvite, parseResumeRecord, type Invite } from './link';
import { feedbackText } from './calibration/engine';
import { identityStore, type DeviceIdentity } from './pairing/store';
import { DeviceClient } from './protocol/client';
import { screen, type ScreenInput } from './ui/view';
import { drawSkeleton, framing } from './ui/framing';
import { Capture, type CaptureStatus } from './capture';
import { privacyBanner } from './status';
import { readHandsEnabled, saveHandsEnabled } from './settings';
import { motionSample } from './ui/motion-sample';

// Consume before asynchronous work, storage and service-worker registration.
let invite: ReturnType<typeof takeInvite>;
let inviteError = false;
try { invite = takeInvite(); } catch { inviteError = true; }
installNetworkGuard(true);

const app = document.querySelector<HTMLElement>('#app');
if (!app) throw new Error('App root absent');
app.innerHTML = `
  <h1 id="page-title"></h1>
  <label class="language-control" for="language"><span id="language-label"></span>
    <select id="language">
      <option value="ja" lang="ja">日本語</option>
      <option value="en" lang="en">English</option>
      <option value="zh-CN" lang="zh-CN">简体中文</option>
    </select>
  </label>
  <section id="motion-sample" class="state-panel motion-sample" aria-labelledby="sample-title" hidden>
    <h2 id="sample-title"></h2>
    <canvas id="sample-skeleton" aria-hidden="true"></canvas>
    <button id="sample-play" type="button"></button>
    <a id="desktop-setup" href="./desktop-setup.html" hreflang="en"></a>
  </section>
  <section class="state-panel" aria-labelledby="title">
    <h2 id="title" role="status"></h2>
    <p id="confirmation" role="status" hidden></p>
    <p id="qr-help" tabindex="-1" hidden></p>
  </section>
  <div id="preview-area" class="preview-area" hidden>
    <video id="preview" autoplay playsinline muted></video>
    <canvas id="skeleton" aria-hidden="true"></canvas>
  </div>
  <div class="actions"><button id="primary"></button></div>
  <details>
    <summary id="details"></summary>
    <p id="banner" role="status"></p>
    <ol id="steps" class="steps">
      <li id="step-1"></li><li id="step-2"></li><li id="step-3"></li>
    </ol>
    <p class="destination"><span id="destination-label"></span> <strong id="destination"></strong></p>
    <p id="guidance"></p>
    <p id="calibration" role="status" hidden></p>
    <p id="error" role="alert"></p>
    <p id="framing" role="status" hidden></p>
    <p id="connection" role="status"></p>
    <p id="metrics"></p>
    <p id="constraints" role="status"></p>
    <p id="warning" role="status"></p>
    <label><input id="hands-enabled" type="checkbox"> <span id="hands-label"></span></label>
    <p id="camera-limits"></p>
    <p id="privacy"></p>
    <p id="relay"></p>
    <p id="vrchat"></p>
    <p id="framing-limit"></p>
    <button id="forget" class="secondary"></button>
  </details>
`;
function element<T extends HTMLElement>(id: string): T {
  const value = document.getElementById(id);
  if (!value) throw new Error('UI element absent');
  return value as T;
}
const primary = element<HTMLButtonElement>('primary');
const samplePanel = element('motion-sample');
const sample = motionSample(element<HTMLCanvasElement>('sample-skeleton'), element<HTMLButtonElement>('sample-play'));
const canvas = element<HTMLCanvasElement>('skeleton');
const video = element<HTMLVideoElement>('preview');
const handsControl = element<HTMLInputElement>('hands-enabled');
handsControl.checked = readHandsEnabled();
handsControl.addEventListener('change', () => {
  saveHandsEnabled(handsControl.checked);
  capture?.setHandsEnabled(handsControl.checked);
  client?.setHandsEnabled(handsControl.checked);
});
const state: ScreenInput = { linked: false, ready: false, reconnecting: false, connection: '', sas: '', active: false, starting: false, calibrating: false, error: '' };
let client: DeviceClient | undefined;
let capture: Capture | undefined;
let forgetting = false;
let bootTask: Promise<void>;
let language = detectLanguage(navigator.languages);
let calibrationFeedback: CalibrationFeedback | undefined;
let captureStatus: CaptureStatus | undefined;
let warning = '';
let destination: CopyKey = 'unpaired';
let framingText: string = copy.noPerson.ja;
let retryCamera = false;
let attempt = 0;
let overlayExpiry: ReturnType<typeof setTimeout> | undefined;

const languageSelect = element<HTMLSelectElement>('language');
const textBindings = {
  'sample-title': 'sampleTitle', 'desktop-setup': 'desktopSetup',
  'page-title': 'pageTitle', 'language-label': 'language', details: 'details',
  'step-1': 'scanStep', 'step-2': 'confirmStep', 'step-3': 'startStep',
  'destination-label': 'destination', 'hands-label': 'hands', 'camera-limits': 'cameraLimits',
  privacy: 'privacy', relay: 'relay', vrchat: 'vrchat', 'framing-limit': 'framingLimit', forget: 'forget',
} satisfies Record<string, CopyKey>;
const ariaBindings = { confirmation: 'confirmation', preview: 'preview', steps: 'steps' } satisfies Record<string, CopyKey>;

function renderLanguage(): void {
  document.documentElement.lang = language;
  document.title = copy.pageTitle[language];
  languageSelect.value = language;
  for (const [id, key] of Object.entries(textBindings)) element(id).textContent = copy[key][language];
  for (const [id, key] of Object.entries(ariaBindings)) element(id).setAttribute('aria-label', copy[key][language]);
  sample.setLanguage(language);
  render();
}
languageSelect.addEventListener('change', () => {
  const selected = languageSelect.value as Language;
  if (!languages.includes(selected)) return;
  language = selected;
  renderLanguage();
});

function clearOverlay(): void {
  clearTimeout(overlayExpiry);
  drawSkeleton(canvas);
  framingText = copy.noPerson.ja;
  element('framing').textContent = copy.noPerson[language];
}
function render(): void {
  const view = screen(state);
  samplePanel.hidden = state.linked || state.active || state.starting;
  if (samplePanel.hidden) sample.pause();
  const translate = (message: string) => localize(message, language);
  element('title').textContent = translate(view.title);
  const qrHelp = element('qr-help');
  qrHelp.hidden = view.kind !== 'unpaired';
  qrHelp.textContent = view.kind === 'unpaired' ? translate(view.guidance) : '';
  // The alert already announces the error; avoid repeating it as guidance.
  element('guidance').textContent = view.kind === 'unpaired' || view.guidance === state.error ? '' : translate(view.guidance);
  element('error').textContent = translate(state.error) + (state.error && retryCamera ? ` ${copy.retryCamera[language]}` : '');
  element('banner').textContent = translate(privacyBanner(state.active, undefined, state.calibrating));
  element('confirmation').hidden = view.kind !== 'sas';
  element('confirmation').textContent = view.kind === 'sas' ? state.sas : '';
  element('calibration').hidden = !state.active || !state.calibrating;
  element('calibration').textContent = calibrationFeedback ? feedbackText(calibrationFeedback, language) : copy.boardDefault[language];
  element('preview-area').hidden = !state.active;
  element('framing').hidden = !state.active || state.calibrating;
  if (!state.active || state.calibrating) clearOverlay();
  primary.textContent = translate(view.label);
  primary.disabled = view.disabled;
  primary.classList.toggle('stop', view.action === 'stop');
  element('connection').textContent = translate(state.connection || copy.unpaired.ja);
  element('destination').textContent = copy[destination][language];
  element('framing').textContent = translate(framingText);
  element('warning').textContent = translate(warning);
  const status = captureStatus;
  element('constraints').textContent = status?.active ? (status.constraints.length ?
    `${copy.captureLimits[language]} ${status.constraints.map(translate).join(' / ')}${copy.checkCalibration[language]}` :
    copy.controlsLocked[language]) : '';
  const settings = status?.width ?
    `${status.width} × ${status.height} / ${status.fps ? status.fps.toFixed(1) + ' fps' : copy.unknownFps[language]}` : '—';
  const inference = status?.width ? `${status.inferenceMs.toFixed(1)} ms` : '—';
  element('metrics').textContent = `${copy.captureSettings[language]} ${settings} / ${copy.inference[language]} ${inference}`;
  for (let step = 1; step <= 3; step++) {
    const item = element(`step-${step}`);
    if (step === view.step) item.setAttribute('aria-current', 'step'); else item.removeAttribute('aria-current');
  }
}
function connect(identity: DeviceIdentity, parsed?: Invite): void {
  client?.close();
  state.linked = true; state.ready = false; state.reconnecting = !parsed; state.sas = '';
  state.connection = copy.connecting.ja;
  destination = parsed ? 'invitedPc' : 'approvedWaiting';
  client = new DeviceClient(identity, (text, ready) => {
    state.connection = text; state.ready = ready;
    if (ready) {
      state.sas = ''; state.reconnecting = true; state.error = ''; retryCamera = false;
      destination = 'approvedPc';
    } else if (text !== copy.pairing.ja) state.sas = '';
    render();
  }, () => capture?.sendDescriptor(), () => {
    state.ready = false; state.sas = ''; calibrationFeedback = undefined;
    capture?.stop(copy.pcDisconnected.ja);
    destination = 'pcWaiting';
    render();
  }, parsed, sas => { state.sas = sas; render(); },
  control => capture?.setCalibration(control), feedback => {
    if (feedback.cameraIndex !== 0 || !state.active || !state.calibrating) return;
    calibrationFeedback = feedback; render();
  });
  capture = new Capture(video, client, status => {
    state.active = status.active; state.calibrating = status.calibrating;
    if (!status.calibrating) calibrationFeedback = undefined;
    captureStatus = status;
    warning = status.reason;
    if (!status.active && /エラー|できません|不正|中断|フレーム停止|終了しました/.test(status.reason)) {
      state.error = status.reason; retryCamera = true;
    }
    render();
  }, text => { warning = text; element('warning').textContent = localize(warning, language); }, frame => {
    if (!state.active || state.calibrating) return;
    video.classList.toggle('mirrored', frame.mirrored);
    drawSkeleton(canvas, frame);
    framingText = framing(frame);
    element('framing').textContent = localize(framingText, language);
    clearTimeout(overlayExpiry);
    overlayExpiry = setTimeout(clearOverlay, 1500);
  });
  capture.setHandsEnabled(handsControl.checked);
  client.setHandsEnabled(handsControl.checked);
  render(); client.connect();
}
primary.addEventListener('click', () => {
  const action = screen(state).action;
  if (action === 'stop') { attempt++; state.starting = false; capture?.stop(); render(); return; }
  if (action === 'retry') { location.reload(); return; }
  if (action === 'instructions') { element('qr-help').focus(); return; }
  if (action !== 'start' || !capture || !client?.ready || state.starting) return;
  const current = ++attempt;
  state.starting = true; state.error = ''; retryCamera = false; render();
  void capture.start().catch(() => {
      if (current === attempt) { state.error = copy.startFailed.ja; retryCamera = false; }
  }).finally(() => { if (current === attempt) { state.starting = false; render(); } });
});
element('forget').addEventListener('click', () => {
  if (forgetting || !window.confirm(copy.confirmForget[language])) return;
  forgetting = true; attempt++; state.starting = false;
  capture?.stop(); client?.close(); state.ready = false; state.sas = ''; render();
  const closing = client;
  void bootTask.catch(() => {}).then(() => closing?.settled()).then(() => identityStore('write')).then(() => {
    client = undefined; capture = undefined;
    state.linked = false; state.connection = ''; state.error = ''; retryCamera = false; state.sas = '';
    destination = 'unpaired';
    warning = copy.forgotten.ja;
    render();
  }).catch(() => { state.error = copy.forgetFailed.ja; retryCamera = false; render(); })
    .finally(() => { forgetting = false; });
});
renderLanguage();

async function boot(): Promise<void> {
  if (!isSecureContext || location.protocol !== 'https:') throw new Error(copy.httpsRequired.ja);
  if (inviteError) throw new Error(copy.invalidInvite.ja);
  if (invite) {
    const parsed = await parseInvite(invite, Math.floor(Date.now() / 1000));
    invite = undefined;
    let identity = await identityStore('read');
    if (!identity?.keys || identity.keys.privateKey.extractable) {
      const keys = await crypto.subtle.generateKey({ name: 'ECDSA', namedCurve: 'P-256' }, false, ['sign', 'verify']);
      identity = { keys };
    } else identity = { keys: identity.keys };
    if (forgetting) { parsed.token.fill(0); parsed.signalingSecret.fill(0); return; }
    await identityStore('write', identity);
    if (!forgetting) connect(identity, parsed); else { parsed.token.fill(0); parsed.signalingSecret.fill(0); }
  } else {
    const identity = await identityStore('read');
    if (identity?.resume && !forgetting) {
      await parseResumeRecord(identity.resume, new Uint8Array(await crypto.subtle.exportKey('raw', identity.keys.publicKey)));
      if (!forgetting) connect(identity);
    }
  }
  if ('serviceWorker' in navigator) {
    // Waiting updates activate after all pages close; no mid-capture takeover.
    await navigator.serviceWorker.register('./sw.js', { scope: './', updateViaCache: 'none' });
  }
}

bootTask = boot();
void bootTask.catch(error => {
  invite = undefined;
  state.error = error instanceof Error && ([copy.httpsRequired.ja, copy.invalidInvite.ja, copy.pairAgain.ja].includes(error.message)) ? error.message :
    copy.setupFailed.ja;
  render();
});
