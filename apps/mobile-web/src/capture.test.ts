import { afterEach, beforeEach, expect, it, vi } from 'vitest';
import { Capture } from './capture';
import type { Envelope } from './gen/mocap/v1/mocap_pb';
import type { DeviceClient } from './protocol/client';
import type { CameraSettings } from './controls';

const inference = vi.hoisted(() => ({ run: vi.fn(), close: vi.fn() }));
const calibration = vi.hoisted(() => ({ run: vi.fn(), close: vi.fn() }));
vi.mock('./calibration/engine', () => ({ CalibrationEngine: class {
  initialize = async () => {};
  run = calibration.run;
  close = calibration.close;
} }));
vi.mock('./inference/engine', () => ({ InferenceEngine: class {
  mainThread = false;
  initialize = async () => {};
  run = inference.run;
  close = inference.close;
} }));

class Track extends EventTarget {
  readyState = 'live'; muted = false;
  settings: CameraSettings = { width: 640, height: 480, frameRate: 24, facingMode: 'environment', deviceId: 'local-camera' };
  capabilities: object = {};
  getCapabilities = () => this.capabilities;
  applyConstraints = vi.fn(async (constraints: { advanced: object[] }) => { Object.assign(this.settings, ...constraints.advanced); });
  getSettings = () => this.settings;
  stop = vi.fn(() => { this.readyState = 'ended'; });
}
let capture: Capture;
let track: Track;
let other: Track;
let doc: EventTarget & { hidden: boolean };
let callback: VideoFrameRequestCallback;
let gum: ReturnType<typeof vi.fn>;
let messages: Envelope[];
let video: HTMLVideoElement;
let statuses: { active: boolean; reason: string; constraints: string[] }[];

beforeEach(() => {
  vi.useFakeTimers();
  inference.run.mockReset(); inference.close.mockReset();
  calibration.run.mockReset(); calibration.close.mockReset();
  track = new Track(); other = new Track();
  doc = Object.assign(new EventTarget(), { hidden: false });
  vi.stubGlobal('document', doc); vi.stubGlobal('window', new EventTarget());
  vi.stubGlobal('screen', { orientation: { angle: 0 } });
  gum = vi.fn().mockResolvedValue({ getTracks: () => [track, other], getVideoTracks: () => [track] });
  vi.stubGlobal('navigator', { mediaDevices: { getUserMedia: gum } });
  video = { srcObject: null, currentTime: 0, videoWidth: 640, videoHeight: 480,
    play: async () => {}, pause: vi.fn(), requestVideoFrameCallback: (cb: VideoFrameRequestCallback) => { callback = cb; return 1; },
    cancelVideoFrameCallback: vi.fn(),
  } as unknown as HTMLVideoElement;
  messages = []; statuses = [];
  const client = { ready: true, sessionId: 9007199254740999n, captureTimeAvailable: false,
    send: (message: Envelope) => { messages.push(message); return true; }, sendCapabilities: vi.fn(),
  } as unknown as DeviceClient;
  capture = new Capture(video, client, status => statuses.push(status), vi.fn());
});

it('calibrates only the current camera/epoch, rate-limits corners and suppresses pose output', async () => {
  const { create } = await import('@bufbuild/protobuf');
  const { CalibrationControlSchema, BoardSpecSchema } = await import('./gen/mocap/v1/mocap_pb');
  const board = create(BoardSpecSchema, { boardId: 'board', squaresX: 7, squaresY: 5, squareM: .04, markerM: .03, dictionary: 'DICT_4X4_50' });
  calibration.run.mockResolvedValue([{ id: 0, u: 10.25, v: 20.5 }]);
  inference.run.mockResolvedValue(result());
  await capture.start();
  const control = create(CalibrationControlSchema, { cameraIndex: 0, cameraEpoch: 2, enabled: true, board, maxRateHz: 2 });
  capture.setCalibration(control); tick(1);
  await Promise.resolve(); await Promise.resolve(); await Promise.resolve();
  expect(calibration.run).not.toHaveBeenCalled();
  control.cameraEpoch = 1;
  capture.setCalibration(control);
  await Promise.resolve();
  tick(1000);
  await Promise.resolve(); await Promise.resolve(); await Promise.resolve();
  expect(calibration.run).toHaveBeenCalledOnce();
  expect(messages.filter(message => message.body.case === 'calibrationObservation').at(-1)?.body.value).toMatchObject({
    cameraIndex: 0, cameraEpoch: 1, boardId: 'board', sourceClockId: 10n, frameTimestampNs: 1_000_000_000n,
    corners: [{ id: 0, u: 10.25, v: 20.5 }],
  });
  const poseCount = messages.filter(message => message.body.case === 'pose2dFrame').length;
  tick(1100); await Promise.resolve(); await Promise.resolve(); await Promise.resolve();
  expect(calibration.run).toHaveBeenCalledOnce();
  expect(messages.filter(message => message.body.case === 'pose2dFrame')).toHaveLength(poseCount);
  control.enabled = false; capture.setCalibration(control);
  expect(calibration.close).toHaveBeenCalledOnce();
  tick(1700); await Promise.resolve(); await Promise.resolve(); await Promise.resolve();
  expect(messages.filter(message => message.body.case === 'pose2dFrame')).toHaveLength(poseCount + 1);
});

it('discards late calibration corners when stopped and rejects unsupported controls', async () => {
  const { create } = await import('@bufbuild/protobuf');
  const { CalibrationControlSchema, BoardSpecSchema } = await import('./gen/mocap/v1/mocap_pb');
  let resolve!: (value: { id: number; u: number; v: number }[]) => void;
  calibration.run.mockImplementation(() => new Promise(done => { resolve = done; }));
  await capture.start();
  capture.setCalibration(create(CalibrationControlSchema, { cameraEpoch: 1, enabled: true, maxRateHz: 5,
    board: create(BoardSpecSchema, { boardId: 'board', squaresX: 7, squaresY: 5, squareM: .04, markerM: .03, dictionary: 'DICT_4X4_50' }),
  }));
  await Promise.resolve(); tick(1);
  capture.stop(); resolve([{ id: 0, u: 10, v: 20 }]);
  await Promise.resolve(); await Promise.resolve();
  expect(messages.filter(message => message.body.case === 'calibrationObservation')).toHaveLength(0);
  expect(calibration.close).toHaveBeenCalled();
});

it('keeps the camera alive when a pending detection is canceled by calibration disable', async () => {
  const { create } = await import('@bufbuild/protobuf');
  const { CalibrationControlSchema, BoardSpecSchema } = await import('./gen/mocap/v1/mocap_pb');
  let reject!: (error: Error) => void;
  calibration.run.mockImplementation(() => new Promise((_done, fail) => { reject = fail; }));
  await capture.start();
  const control = create(CalibrationControlSchema, { cameraEpoch: 1, enabled: true, maxRateHz: 5,
    board: create(BoardSpecSchema, { boardId: 'board', squaresX: 7, squaresY: 5, squareM: .04, markerM: .03, dictionary: 'DICT_4X4_50' }),
  });
  capture.setCalibration(control); await Promise.resolve(); tick(1);
  control.enabled = false; capture.setCalibration(control); reject(new Error('Detector stopped'));
  await Promise.resolve(); await Promise.resolve();
  expect(track.stop).not.toHaveBeenCalled();
  expect(statuses.at(-1)?.active).toBe(true);
});
afterEach(() => { capture.stop(); vi.useRealTimers(); vi.unstubAllGlobals(); });

function tick(now = 1): void {
  callback(now, { captureTime: now, presentationTime: now, expectedDisplayTime: now,
    width: 640, height: 480, mediaTime: 999, presentedFrames: now } as VideoFrameCallbackMetadata);
}
function result() {
  return { points: [{ index: 11, point: { x: 0.25, y: 0.5, visibility: 0.8 } }], inferenceUs: 1234,
    endedAtMs: performance.now(), timeOriginMs: performance.timeOrigin };
}
it('requests audio:false and reports actual settings, then stops every track', async () => {
  await capture.start();
  expect(gum.mock.calls[0][0].audio).toBe(false);
  expect(gum.mock.calls[0][0].video.facingMode).toBe('environment');
  const descriptor = messages.find(message => message.body.case === 'cameraDescriptor');
  expect(descriptor?.body.value).toMatchObject({ width: 640, height: 480, fps: 24, cameraEpoch: 1 });
  expect(descriptor?.body.value).toMatchObject({ focusLocked: false, exposureLocked: false, whiteBalanceLocked: false });
  expect(statuses.at(-1)?.constraints).toEqual(['フォーカス固定不可', '露出固定不可', 'ホワイトバランス固定不可']);
  capture.stop();
  expect(track.stop).toHaveBeenCalledOnce(); expect(other.stop).toHaveBeenCalledOnce();
  expect(video.srcObject).toBe(null);
  expect(messages.at(-1)?.body).toMatchObject({ case: 'health', value: { trackLive: false, queueDepth: 0 } });
});
it('reports confirmed camera locks and changes epoch when a lock or zoom changes', async () => {
  track.capabilities = { focusMode: ['manual'], exposureMode: ['manual'], whiteBalanceMode: ['manual'], zoom: { min: 1, max: 4 } };
  track.settings.zoom = 2;
  inference.run.mockResolvedValue(result());
  await capture.start();
  expect(messages.find(message => message.body.case === 'cameraDescriptor')?.body.value).toMatchObject({
    focusLocked: true, exposureLocked: true, whiteBalanceLocked: true,
  });
  expect(statuses.at(-1)?.constraints).toEqual([]);
  track.settings.focusMode = 'continuous'; tick(1);
  await Promise.resolve(); await Promise.resolve();
  expect(messages.filter(message => message.body.case === 'cameraDescriptor').at(-1)?.body.value).toMatchObject({ cameraEpoch: 2, focusLocked: false });
  track.settings.zoom = 3; tick(2);
  await Promise.resolve(); await Promise.resolve();
  expect(messages.filter(message => message.body.case === 'cameraDescriptor').at(-1)?.body.value).toMatchObject({ cameraEpoch: 3 });
});
it('drops instead of queueing while inference is in flight and ignores late results after stop', async () => {
  let resolve!: (value: ReturnType<typeof result>) => void;
  inference.run.mockImplementation(() => new Promise(done => { resolve = done; }));
  await capture.start(); tick(1); tick(2); tick(3);
  expect(inference.run).toHaveBeenCalledOnce();
  capture.stop(); resolve(result());
  await Promise.resolve(); await Promise.resolve();
  expect(messages.filter(message => message.body.case === 'pose2dFrame')).toHaveLength(0);
});
it('sends only source-pixel allowlisted joints, timestamps and inference timing', async () => {
  inference.run.mockResolvedValue(result());
  await capture.start(); tick(10);
  await Promise.resolve(); await Promise.resolve();
  const frame = messages.find(message => message.body.case === 'pose2dFrame');
  expect(frame?.body.value).toMatchObject({ sessionId: 9007199254740999n, sequence: 1n, sourceClockId: 10n,
    frameTimestampNs: 10_000_000n, imageWidth: 640, imageHeight: 480, inferenceUs: 1234,
    cropToImage: { a: 1, d: 1 }, joints: [{ joint: 5, u: 160, v: 240 }],
  });
});
it('sends face and cheap palm details by default and full hands only while opted in', async () => {
  const details = [{ index: 42, point: { x: .25, y: .5, visibility: .8 } },
    { index: 0, point: { x: .4, y: .6, presence: .8 } }];
  const hands = Array.from({ length: 21 }, (_, index) => ({ index, point: { x: .5, y: .5, presence: .9 } }));
  inference.run.mockResolvedValue({ ...result(), details, hands, handsTimestampMs: performance.now() });
  await capture.start(); tick(1);
  await Promise.resolve(); await Promise.resolve(); await Promise.resolve();
  const frames = () => messages.flatMap(m => m.body.case === 'pose2dFrame' ? [m.body.value] : []);
  expect(frames().at(-1)?.details).toHaveLength(2);
  expect(frames().at(-1)?.details.find(p => p.joint === 0)?.score).toBe(.4);
  expect(frames().at(-1)?.details.find(p => p.joint === 42)).toMatchObject({ u: 160, v: 240, score: .8 });
  capture.setHandsEnabled(true); tick(30);
  await Promise.resolve(); await Promise.resolve(); await Promise.resolve();
  expect(frames().at(-1)?.details).toHaveLength(22);
  expect(frames().at(-1)?.details.find(p => p.joint === 0)?.score).toBe(.9);
  capture.setHandsEnabled(false); tick(60);
  await Promise.resolve(); await Promise.resolve(); await Promise.resolve();
  expect(frames().at(-1)?.details).toHaveLength(2);
  capture.setHandsEnabled(true);
  inference.run.mockResolvedValue({ ...result(), details, hands, handsTimestampMs: performance.now() - 100 });
  tick(90); await Promise.resolve(); await Promise.resolve(); await Promise.resolve();
  expect(frames().at(-1)?.details).toHaveLength(2);
});
it('suppresses late full hand results if opt-in changes while inference is running', async () => {
  let resolve!: (value: object) => void;
  inference.run.mockImplementation(() => new Promise(done => { resolve = done; }));
  capture.setHandsEnabled(true);
  await capture.start(); tick(1);
  capture.setHandsEnabled(false);
  resolve({ ...result(), details: [{ index: 0, point: { x: .4, y: .6, presence: .8 } }],
    handsTimestampMs: performance.now(),
    hands: Array.from({ length: 21 }, (_, index) => ({ index, point: { x: .5, y: .5, presence: .9 } })) });
  await Promise.resolve(); await Promise.resolve();
  const frame = messages.flatMap(m => m.body.case === 'pose2dFrame' ? [m.body.value] : []).at(-1);
  expect(frame?.joints).toHaveLength(1);
  expect(frame?.details).toHaveLength(1);
  expect(frame?.details[0].score).toBe(.4);
});
for (const event of ['mute', 'ended', 'visibilitychange', 'stall']) {
  it(`stops observations and sends Health on ${event}`, async () => {
    await capture.start();
    if (event === 'visibilitychange') { doc.hidden = true; doc.dispatchEvent(new Event(event)); }
    else if (event === 'stall') { await vi.advanceTimersByTimeAsync(3000); }
    else { track.dispatchEvent(new Event(event)); }
    expect(statuses.at(-1)?.active).toBe(false);
    expect(track.stop).toHaveBeenCalled();
    expect(messages.at(-1)?.body).toMatchObject({ case: 'health', value: { trackLive: false } });
  });
}
it('increments epoch and suppresses a frame if geometry changes during inference', async () => {
  let resolve!: (value: ReturnType<typeof result>) => void;
  inference.run.mockImplementation(() => new Promise(done => { resolve = done; }));
  await capture.start(); tick();
  screen.orientation.angle = 90;
  resolve(result()); await Promise.resolve(); await Promise.resolve();
  expect(messages.filter(message => message.body.case === 'pose2dFrame')).toHaveLength(0);
  const descriptors = messages.filter(message => message.body.case === 'cameraDescriptor');
  expect(descriptors.at(-1)?.body.value).toMatchObject({ cameraEpoch: 2, orientation: 2 });
});
