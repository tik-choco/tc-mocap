import './style.css';
import { installNetworkGuard } from './privacy';
import { takeInvite } from './pairing/pair';
import { parseInvite, parseResumeRecord, type Invite } from './link';
import { feedbackText } from './calibration/engine';
import { identityStore, type DeviceIdentity } from './pairing/store';
import { DeviceClient } from './protocol/client';
import { screen, type ScreenInput } from './ui/view';
import { drawSkeleton, framing } from './ui/framing';
import { Capture } from './capture';
import { privacyBanner } from './status';
import { readHandsEnabled, saveHandsEnabled } from './settings';

// Consume before asynchronous work, storage and service-worker registration.
let invite: ReturnType<typeof takeInvite>;
let inviteError = false;
try { invite = takeInvite(); } catch { inviteError = true; }
installNetworkGuard(true);

const app = document.querySelector<HTMLElement>('#app');
if (!app) throw new Error('App root absent');
app.innerHTML = `
  <h1>tc-mocap</h1>
  <section class="state-panel" aria-labelledby="title">
    <h2 id="title" role="status">未ペアリング</h2>
    <p id="confirmation" aria-label="PCと照合する6桁の番号" role="status" hidden></p>
    <p id="qr-help" tabindex="-1" hidden></p>
  </section>
  <div id="preview-area" class="preview-area" hidden>
    <video id="preview" autoplay playsinline muted aria-label="端末内のカメラプレビュー"></video>
    <canvas id="skeleton" aria-hidden="true"></canvas>
  </div>
  <div class="actions"><button id="primary">QRを読み取る手順を確認</button></div>
  <details>
    <summary>詳細</summary>
    <p id="banner" role="status">撮影停止中</p>
    <ol class="steps" aria-label="撮影までの手順">
      <li id="step-1">①PCのQRを読み取る</li><li id="step-2">②番号を確認</li><li id="step-3">③撮影開始</li>
    </ol>
    <p class="destination">送信先: <strong id="destination">未ペアリング</strong></p>
    <p id="guidance"></p>
    <p id="calibration" role="status" hidden></p>
    <p id="error" role="alert"></p>
    <p id="framing" role="status" hidden></p>
    <p id="connection" role="status">未ペアリング</p>
    <p id="metrics">実撮影設定: — / 推論: —</p>
    <p id="constraints" role="status"></p>
    <p id="warning" role="status"></p>
    <label><input id="hands-enabled" type="checkbox">指も送る（近くで撮影向け）</label>
    <p>手ぶれ補正・自動レンズ切替の停止は未確認。撮影条件を変えたら再校正してください。画面ロック・バックグラウンドでの連続撮影は保証されません。</p>
    <p>映像は端末内で処理し、関節・校正点を認証済みPCへ暗号化送信します。録画・音声取得はありません。</p>
    <p>接続準備だけ公開リレーを経由します（内容は暗号化。時刻・サイズ・接続元IPは見えます）。映像・関節・校正点はリレーへ送りません。通信経路の監査は未実施です。</p>
    <p>VRChatへ渡した姿勢はVRChatの通信対象です。実機精度は未検証です。</p>
    <p>全身判定は目安です。頭部は判定対象外です。</p>
    <button id="forget" class="secondary">端末を忘れる・再ペアリング</button>
  </details>
`;
function element<T extends HTMLElement>(id: string): T {
  const value = document.getElementById(id);
  if (!value) throw new Error('UI element absent');
  return value as T;
}
const primary = element<HTMLButtonElement>('primary');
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
let calibrationText = '';
let attempt = 0;
let overlayExpiry: ReturnType<typeof setTimeout> | undefined;

function clearOverlay(): void {
  clearTimeout(overlayExpiry);
  drawSkeleton(canvas);
  element('framing').textContent = '人物が見つかりません';
}
function render(): void {
  const view = screen(state);
  element('title').textContent = view.title;
  const qrHelp = element('qr-help');
  qrHelp.hidden = view.kind !== 'unpaired';
  qrHelp.textContent = view.kind === 'unpaired' ? view.guidance : '';
  // The alert already announces the error; avoid repeating it as guidance.
  element('guidance').textContent = view.kind === 'unpaired' || view.guidance === state.error ? '' : view.guidance;
  element('error').textContent = state.error;
  element('banner').textContent = privacyBanner(state.active, undefined, state.calibrating);
  element('confirmation').hidden = view.kind !== 'sas';
  element('confirmation').textContent = view.kind === 'sas' ? state.sas : '';
  element('calibration').hidden = !state.active || !state.calibrating;
  element('calibration').textContent = calibrationText || 'ボード全体を映してください。';
  element('preview-area').hidden = !state.active;
  element('framing').hidden = !state.active || state.calibrating;
  if (!state.active || state.calibrating) clearOverlay();
  primary.textContent = view.label;
  primary.disabled = view.disabled;
  primary.classList.toggle('stop', view.action === 'stop');
  element('connection').textContent = state.connection || '未ペアリング';
  for (let step = 1; step <= 3; step++) {
    const item = element(`step-${step}`);
    if (step === view.step) item.setAttribute('aria-current', 'step'); else item.removeAttribute('aria-current');
  }
}
function connect(identity: DeviceIdentity, parsed?: Invite): void {
  client?.close();
  state.linked = true; state.ready = false; state.reconnecting = !parsed; state.sas = '';
  state.connection = '接続中';
  element('destination').textContent = parsed ? '招待で指定したPC（確認待ち）' : '承認済みPC（再接続待ち）';
  client = new DeviceClient(identity, (text, ready) => {
    state.connection = text; state.ready = ready;
    if (ready) {
      state.sas = ''; state.reconnecting = true; state.error = '';
      element('destination').textContent = '承認済みPC（LAN・暗号化）';
    } else if (!/ペアリング中/.test(text)) state.sas = '';
    render();
  }, () => capture?.sendDescriptor(), () => {
    state.ready = false; state.sas = ''; calibrationText = '';
    capture?.stop('PCとの接続が終了しました。');
    element('destination').textContent = 'PCとの接続待ち（送信停止）';
    render();
  }, parsed, sas => { state.sas = sas; render(); },
  control => capture?.setCalibration(control), feedback => {
    if (feedback.cameraIndex !== 0 || !state.active || !state.calibrating) return;
    calibrationText = feedbackText(feedback); render();
  });
  capture = new Capture(video, client, status => {
    state.active = status.active; state.calibrating = status.calibrating;
    if (!status.calibrating) calibrationText = '';
    element('constraints').textContent = status.active ? (status.constraints.length ?
      `撮影制約: ${status.constraints.join(' / ')}。校正条件と幾何整合性の確認が必要です。` : 'フォーカス・露出・ホワイトバランス固定済み') : '';
    element('metrics').textContent = status.width ?
      `実撮影設定: ${status.width} × ${status.height} / ${status.fps ? status.fps.toFixed(1) + ' fps' : 'fps非提供'} / 推論: ${status.inferenceMs.toFixed(1)} ms` : '実撮影設定: — / 推論: —';
    element('warning').textContent = status.reason;
    if (!status.active && /エラー|できません|不正|中断|フレーム停止|終了しました/.test(status.reason)) state.error = `${status.reason} カメラの許可とPC接続を確認して再試行してください。`;
    render();
  }, text => { element('warning').textContent = text; }, frame => {
    if (!state.active || state.calibrating) return;
    video.classList.toggle('mirrored', frame.mirrored);
    drawSkeleton(canvas, frame);
    element('framing').textContent = framing(frame);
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
  state.starting = true; state.error = ''; render();
  void capture.start().catch(() => {
      if (current === attempt) state.error = '撮影できません。カメラの許可とモデルの読み込みを確認してください。';
  }).finally(() => { if (current === attempt) { state.starting = false; render(); } });
});
element('forget').addEventListener('click', () => {
    if (forgetting || !window.confirm('鍵とPCへの接続記録を削除しますか？再接続には新しいQRとPCの承認が必要です。')) return;
  forgetting = true; attempt++; state.starting = false;
  capture?.stop(); client?.close(); state.ready = false; state.sas = ''; render();
  const closing = client;
  void bootTask.catch(() => {}).then(() => closing?.settled()).then(() => identityStore('write')).then(() => {
    client = undefined; capture = undefined;
    state.linked = false; state.connection = ''; state.error = ''; state.sas = '';
    element('destination').textContent = '未ペアリング';
    element('warning').textContent = '端末鍵を削除しました。PC側でも旧端末を削除し、新しいQRを開いてください。';
    render();
  }).catch(() => { state.error = '端末鍵を削除できませんでした。ブラウザのサイトデータを確認してください。'; render(); })
    .finally(() => { forgetting = false; });
});
render();

async function boot(): Promise<void> {
  if (!isSecureContext || location.protocol !== 'https:') throw new Error('この端末にはHTTPS配信が必要です。');
  if (inviteError) throw new Error('招待リンクが不正です。PCで新しいQRを発行してください。');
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
  state.error = error instanceof Error && (error.message.startsWith('この端末') || error.message === '再ペアリングが必要です') ? error.message :
    '初期設定に失敗しました。PC側の受付・承認を確認し、新しいQRを開いてください。';
  render();
});
