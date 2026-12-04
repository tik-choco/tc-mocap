import { afterEach, beforeEach, expect, it, vi } from 'vitest';
import type { CaptureStatus } from '../capture';
import type { DisplayFrame } from './framing';

const mocks = vi.hoisted(() => ({
  store: vi.fn(), confirm: vi.fn(), start: vi.fn(), stop: vi.fn(), captureHands: vi.fn(), clientHands: vi.fn(),
  status: undefined as unknown as (text: string, ready: boolean) => void,
  sas: undefined as unknown as (sas: string) => void,
  update: undefined as unknown as (status: CaptureStatus) => void,
  display: undefined as unknown as (frame: DisplayFrame) => void,
}));
vi.mock('../privacy', () => ({ installNetworkGuard: vi.fn() }));
vi.mock('../pairing/pair', () => ({ takeInvite: () => undefined }));
vi.mock('../pairing/store', () => ({ identityStore: mocks.store }));
vi.mock('../link', () => ({ parseInvite: vi.fn(), parseResumeRecord: vi.fn() }));
vi.mock('../calibration/engine', () => ({ feedbackText: () => 'ボードを動かしてください' }));
vi.mock('../protocol/client', () => ({ DeviceClient: class {
  ready = true;
  constructor(_identity: unknown, status: typeof mocks.status, _ready: unknown, _goodbye: unknown, _invite: unknown, sas: typeof mocks.sas) { mocks.status = status; mocks.sas = sas; }
  connect() {} close() {} settled = async () => {};
  setHandsEnabled = mocks.clientHands;
} }));
vi.mock('../capture', () => ({ Capture: class {
  start = mocks.start; stop = mocks.stop;
  setHandsEnabled = mocks.captureHands;
  constructor(_video: unknown, _client: unknown, update: typeof mocks.update, _warning: unknown, display: typeof mocks.display) { mocks.update = update; mocks.display = display; }
} }));
class Element {
  content: string | undefined;
  get textContent() { return this.content ?? ''; }
  set textContent(value: string) { this.content = value; }
  value = '';
  hidden = false; disabled = false; checked = false;
  private html = '';
  get innerHTML() { return this.html; }
  set innerHTML(value: string) {
    this.html = value;
    for (const tag of value.matchAll(/<[^>]+\bid="([^"]+)"[^>]*>/g)) {
      const live = elements.get(tag[1]!); if (live) live.hidden = /\shidden(?:\s|>)/.test(tag[0]);
    }
  }
  width = 1000; height = 500;
  attrs = new Map<string, string>(); handlers = new Map<string, () => void>();
  classList = { toggle: vi.fn() }; focus = vi.fn();
  context = { clearRect: vi.fn(), beginPath: vi.fn(), moveTo: vi.fn(), lineTo: vi.fn(), stroke: vi.fn(), arc: vi.fn(), fill: vi.fn(), lineWidth: 0 };
  getContext = () => this.context;
  addEventListener(type: string, action: () => void) { this.handlers.set(type, action); }
  setAttribute(key: string, value: string) { this.attrs.set(key, value); }
  removeAttribute(key: string) { this.attrs.delete(key); }
  click() { if (!this.disabled) this.handlers.get('click')?.(); }
}
let elements: Map<string, Element>;
const element = (id: string) => elements.get(id)!;
const status = (extra: Partial<CaptureStatus> = {}): CaptureStatus => ({ active: false, calibrating: false, width: 1000, height: 500, fps: 30, inferenceMs: 1, reason: '', constraints: [], ...extra });
beforeEach(async () => {
  vi.resetModules(); vi.useFakeTimers(); vi.clearAllMocks();
  elements = new Map(['page-title', 'language-label', 'language', 'details', 'steps', 'destination-label', 'hands-label', 'camera-limits', 'privacy', 'relay', 'vrchat', 'framing-limit', 'app', 'primary', 'banner', 'title', 'guidance', 'error', 'confirmation', 'calibration', 'preview-area', 'preview', 'skeleton', 'framing', 'connection', 'step-1', 'step-2', 'step-3', 'destination', 'metrics', 'constraints', 'warning', 'qr-help', 'forget', 'hands-enabled'].map(id => [id, new Element()]));
  mocks.status = undefined as unknown as typeof mocks.status;
  for (const id of ['motion-sample', 'sample-title', 'sample-skeleton', 'sample-play', 'desktop-setup']) {
    elements.set(id, new Element());
  }
  mocks.store.mockResolvedValue({ keys: { publicKey: {} }, resume: {} });
  mocks.start.mockResolvedValue(undefined);
  mocks.stop.mockImplementation(() => mocks.update(status()));
  vi.stubGlobal('document', { documentElement: { lang: '' }, querySelector: () => element('app'), getElementById: (id: string) => element(id) });
  vi.stubGlobal('isSecureContext', true); vi.stubGlobal('location', { protocol: 'https:', reload: vi.fn() });
  vi.stubGlobal('navigator', {}); vi.stubGlobal('window', { confirm: mocks.confirm });
  vi.stubGlobal('crypto', { subtle: { exportKey: async () => new ArrayBuffer(0) } });
  await import('../main');
  await vi.waitFor(() => expect(mocks.status).toBeTypeOf('function'));
});
afterEach(() => { vi.useRealTimers(); vi.unstubAllGlobals(); });
function visibleText() {
  type Node = { tag: string; attrs: string; children: (Node | string)[] };
  const root: Node = { tag: 'root', attrs: '', children: [] }, stack = [root];
  for (const part of element('app').innerHTML.match(/<[^>]+>|[^<]+/g) ?? []) {
    if (part.startsWith('</')) { stack.pop(); continue; }
    if (!part.startsWith('<')) { stack.at(-1)!.children.push(part); continue; }
    const [, tag, attrs] = part.match(/^<([\w-]+)([\s\S]*?)>$/) ?? [];
    if (!tag) continue;
    const node: Node = { tag, attrs: attrs ?? '', children: [] }; stack.at(-1)!.children.push(node);
    if (!['input', 'br'].includes(tag)) stack.push(node);
  }
  const read = (node: Node | string): string => {
    if (typeof node === 'string') return node;
    const live = elements.get(node.attrs.match(/\bid="([^"]+)"/)?.[1] ?? '');
    if (live ? live.hidden : /\shidden(?:\s|$)/.test(node.attrs)) return '';
    if (node.tag === 'select') return node.children.filter(c => typeof c !== 'string' && c.attrs.includes(`value="${live?.value}"`)).map(read).join('');
    if (node.tag === 'details') return node.children.filter(c => typeof c !== 'string' && c.tag === 'summary').map(read).join('');
    return live?.content !== undefined ? live.textContent : node.children.map(read).join('');
  };
  return read(root).replace(/\s+/g, '');
}
it('plays bundled skeleton frames and pauses independently of camera capture', () => {
  const draw = element('sample-skeleton').context.arc;
  const initial = draw.mock.calls[0];
  draw.mockClear();
  const request = vi.fn<(frame: FrameRequestCallback) => number>().mockReturnValue(1);
  const cancel = vi.fn();
  vi.stubGlobal('requestAnimationFrame', request);
  vi.stubGlobal('cancelAnimationFrame', cancel);

  const play = element('sample-play');
  play.click();
  expect(play.textContent).toBe('サンプルを一時停止');
  request.mock.calls[0]![0](performance.now() + 300);
  expect(draw).toHaveBeenCalled();
  expect(draw.mock.calls[0]).not.toEqual(initial);
  expect(mocks.start).not.toHaveBeenCalled();

  play.click();
  expect(cancel).toHaveBeenCalledWith(1);
  expect(play.textContent).toBe('サンプルを再生');
});
it('keeps the first screen within its text budget', () => {
  const check = () => { expect([...visibleText()].length, visibleText()).toBeLessThanOrEqual(120); };
  check();
  mocks.sas('000123'); check();
  mocks.status('接続済み', true); check();
  mocks.update(status({ active: true })); check();
  mocks.update(status({ active: true, calibrating: true })); check();
  mocks.update(status({ reason: 'カメラを起動できません' })); check();
});
it('keeps privacy limits and phone recovery in the collapsed details', () => {
  const html = element('app').innerHTML;
  const details = html.match(/<details>[\s\S]*?<\/details>/)?.[0] ?? '';
  expect(html.indexOf('id="banner"')).toBeGreaterThan(html.indexOf('<details>'));
  expect(html.indexOf('id="destination"')).toBeGreaterThan(html.indexOf('<details>'));
  expect(html.match(/<details>/g)).toHaveLength(1);
  expect(element('details').textContent).toBe('詳細');
  expect(element('privacy').textContent).toMatch(/関節・校正点.*認証済みPCへ暗号化送信/);
  expect(element('relay').textContent).toMatch(/接続準備だけ公開リレーを経由/);
  expect(element('relay').textContent).toMatch(/映像・関節・校正点はリレーへ送りません/);
  expect(element('vrchat').textContent).toMatch(/VRChat.*通信対象/);
  expect(details).toMatch(/id="forget"/);
});
it('keeps fingers off by default and applies opt-in to capture and capabilities', () => {
  expect(element('hands-enabled').checked).toBe(false);
  expect(mocks.captureHands).toHaveBeenLastCalledWith(false);
  expect(mocks.clientHands).toHaveBeenLastCalledWith(false);
  element('hands-enabled').checked = true;
  element('hands-enabled').handlers.get('change')!();
  expect(mocks.captureHands).toHaveBeenLastCalledWith(true);
  expect(mocks.clientHands).toHaveBeenLastCalledWith(true);
});
it('shows leading-zero SAS, then start, local preview, calibration guidance and operable stop', async () => {
  mocks.sas('000123'); expect(element('confirmation').textContent).toBe('000123');
  mocks.status('接続済み（暗号化）', true);
  expect(element('confirmation').hidden).toBe(true);
  expect(element('primary').textContent).toBe('撮影開始');
  expect(element('step-3').attrs.get('aria-current')).toBe('step');
  mocks.update(status({ active: true }));
  mocks.display({ width: 1000, height: 500, mirrored: false, points: [] });
  expect(element('banner').textContent).toBe('映像はこの端末内だけ（関節のみ送信）');
  expect(element('primary').disabled).toBe(false);
  mocks.update(status({ active: true, calibrating: true }));
  expect(element('framing').hidden).toBe(true);
  expect(element('calibration').hidden).toBe(false);
  expect(element('banner').textContent).toBe('校正中（ボードの角点のみ送信）');
  element('primary').click();
  expect(mocks.stop).toHaveBeenCalledOnce();
  expect(element('banner').textContent).toBe('撮影停止中');
  expect(element('preview-area').hidden).toBe(true);
});
it('can cancel camera preparation before start resolves and ignores its late failure', async () => {
  let reject!: (reason: Error) => void;
  mocks.start.mockImplementation(() => new Promise((_resolve, fail) => { reject = fail; }));
  mocks.status('接続済み', true); element('primary').click();
  expect(element('primary').textContent).toBe('停止');
  element('primary').click();
  expect(mocks.stop).toHaveBeenCalledOnce();
  reject(new Error('late'));
  await Promise.resolve(); await Promise.resolve();
  expect(element('error').textContent).toBe('');
  expect(element('primary').textContent).toBe('撮影開始');
});
it('requires confirmation before deleting keys', async () => {
  mocks.confirm.mockReturnValue(false); element('forget').click();
  expect(mocks.store.mock.calls.some(([action]) => action === 'write')).toBe(false);
  mocks.confirm.mockReturnValue(true); element('forget').click();
  await vi.waitFor(() => expect(mocks.store).toHaveBeenCalledWith('write'));
  expect(element('primary').textContent).toBe('QRを読み取る手順を確認');
  expect(element('motion-sample').hidden).toBe(false);
  expect([...visibleText()].length).toBeLessThanOrEqual(160);
});

it('expires local skeletons and rejects display callbacks after stop', () => {
  mocks.status('接続済み', true);
  mocks.update(status({ active: true }));
  const frame: DisplayFrame = { width: 1000, height: 500, mirrored: true,
    points: [{ joint: 5, u: 100, v: 250, score: 1 }, { joint: 6, u: 200, v: 250, score: 1 }] };
  mocks.display(frame);
  expect(element('skeleton').context.moveTo).toHaveBeenCalledWith(900, 250);
  const clears = element('skeleton').context.clearRect.mock.calls.length;
  vi.advanceTimersByTime(1500);
  expect(element('skeleton').context.clearRect.mock.calls.length).toBeGreaterThan(clears);
  expect(element('framing').textContent).toBe('人物が見つかりません');
  element('primary').click();
  element('skeleton').context.moveTo.mockClear();
  mocks.display(frame);
  expect(element('skeleton').context.moveTo).not.toHaveBeenCalled();
});

it('switches languages without losing the current capture state', () => {
  mocks.status('接続済み（暗号化）', true);
  mocks.update(status({ active: true }));
  const selector = element('language');
  for (const [lang, title, stop, connection] of [
    ['en', 'Local pose camera', 'Stop', 'Connected (encrypted)'],
    ['zh-CN', '本地姿态摄像头', '停止', '已连接（加密）'],
    ['ja', 'ローカル姿勢カメラ', '停止', '接続済み（暗号化）'],
  ]) {
    selector.value = lang;
    selector.handlers.get('change')!();
    expect(document.documentElement.lang).toBe(lang);
    expect(document.title).toBe(title);
    expect(element('page-title').textContent).toBe(title);
    expect(element('primary').textContent).toBe(stop);
    expect(element('connection').textContent).toBe(connection);
    expect(element('preview-area').hidden).toBe(false);
  }
  expect(mocks.stop).not.toHaveBeenCalled();
});
