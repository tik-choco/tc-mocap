import { webcrypto } from 'node:crypto';
import { create } from '@bufbuild/protobuf';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';
import { DeviceClient } from './client';
import { TimeSyncSchema, Pose2DFrameSchema } from '../gen/mocap/v1/mocap_pb';
import { decode, encode, envelope } from './wire';
import type { Action, Delivery } from '../link';
import type { DeviceIdentity } from '../pairing/store';

const mocks = vi.hoisted(() => ({ store: vi.fn(), seal: vi.fn(), handle: vi.fn(), start: vi.fn(), resume: vi.fn(),
  send: vi.fn(), stopped: vi.fn(), reconnect: vi.fn(), rotate: vi.fn(), secret: undefined as Uint8Array | undefined, actions: [] as Action[],
  connected: undefined as undefined | (() => void), disconnected: undefined as undefined | (() => void),
  receive: undefined as undefined | ((bytes: Uint8Array, time: bigint) => void) }));
vi.mock('../pairing/store', () => ({ identityStore: mocks.store }));
vi.mock('../link', () => ({ DeviceLink: { resume: mocks.resume, pair: mocks.resume } }));
vi.mock('../transport/mist', () => ({ MistTransport: class {
  peerId = 'phone'; send = mocks.send; stop = mocks.stopped; start = async () => {};
  reconnect = mocks.reconnect; rotate = mocks.rotate;
  constructor(_room: string, _peer: string, _status: unknown, connected: () => void,
    receive: typeof mocks.receive, disconnected: () => void, secret?: Uint8Array) {
    mocks.secret = secret;
    mocks.connected = connected; mocks.receive = receive; mocks.disconnected = disconnected;
  }
} }));
const record = { version: 2 as const, signalingSecret: Buffer.from(new Uint8Array(32).fill(3)).toString('base64url'), room: 'a'.repeat(22), pcPeerId: 'pc', pcPublicKey: 'pin', deviceId: '9007199254740999' };
let client: DeviceClient;
let ready: ReturnType<typeof vi.fn>;
beforeEach(() => {
  vi.stubGlobal('crypto', webcrypto); vi.stubGlobal('navigator', {}); vi.stubGlobal('HTMLVideoElement', { prototype: {} });
  vi.clearAllMocks(); mocks.actions = [];
  mocks.start.mockResolvedValue([{ type: 'Send', delivery: 'reliable', bytes: new Uint8Array([1]) }]);
  mocks.handle.mockImplementation(async () => mocks.actions);
  mocks.seal.mockImplementation(async (_delivery: Delivery, bytes: Uint8Array) => bytes);
  mocks.rotate.mockImplementation(() => mocks.disconnected!());
  mocks.resume.mockResolvedValue({ start: mocks.start, handle: mocks.handle, seal: mocks.seal, tick: async () => [] });
  mocks.store.mockResolvedValue(undefined); mocks.send.mockReturnValue(true);
  ready = vi.fn();
  client = new DeviceClient({ keys: {} as CryptoKeyPair, resume: record } as DeviceIdentity, vi.fn(), ready, vi.fn());
  client.connect(); mocks.connected!();
});
afterEach(() => { client.close(); vi.unstubAllGlobals(); });
async function accept(): Promise<void> {
  await vi.waitFor(() => expect(mocks.start).toHaveBeenCalled());
  mocks.actions = [{ type: 'Accepted', deviceId: record.deviceId, resume: record }];
  mocks.receive!(new Uint8Array([0x20, 0]), 9n);
  await vi.waitFor(() => expect(ready).toHaveBeenCalled());
  await vi.waitFor(() => expect(mocks.seal).toHaveBeenCalledTimes(2));
  mocks.actions = [];
}
it('only sends Hello after accepted status and successful resume persistence', async () => {
  expect(client.ready).toBe(false);
  expect(client.send(envelope({ case: 'timeSync', value: create(TimeSyncSchema) }))).toBe(false);
  await accept();
  expect(mocks.store).toHaveBeenCalledWith('write', expect.objectContaining({ resume: record }));
  const hello = decode(mocks.seal.mock.calls[0][1]);
  expect(hello.body).toMatchObject({ case: 'hello', value: { deviceId: 9007199254740999n, sessionId: client.sessionId, mode: 1 } });
  expect(client.sessionId).not.toBe(0n);
});
it('advertises the hand model only while the optional control is enabled', async () => {
  await accept();
  expect(decode(mocks.seal.mock.calls[1][1]).body).toMatchObject({ case: 'capabilities', value: { modelIds: ['mediapipe-pose-landmarker-lite'] } });
  client.setHandsEnabled(true);
  await vi.waitFor(() => expect(mocks.seal).toHaveBeenCalledTimes(3));
  expect(decode(mocks.seal.mock.calls[2][1]).body).toMatchObject({ case: 'capabilities', value: { modelIds: ['mediapipe-pose-landmarker-lite', 'mediapipe-hand-landmarker'] } });
  client.setHandsEnabled(false);
  await vi.waitFor(() => expect(mocks.seal).toHaveBeenCalledTimes(4));
  expect(decode(mocks.seal.mock.calls[3][1]).body).toMatchObject({ case: 'capabilities', value: { modelIds: ['mediapipe-pose-landmarker-lite'] } });
});
it('passes exact data-channel bytes and preserves receive time before asynchronous authentication', async () => {
  await accept();
  mocks.actions = [{ type: 'Deliver', plaintext: encode(envelope({ case: 'timeSync', value: create(TimeSyncSchema, { roundId: 7, hostSendNs: 9007199254740999n }) })) }];
  mocks.receive!(new Uint8Array([0x21, 1]), 123456789n);
  await vi.waitFor(() => expect(mocks.seal).toHaveBeenCalledTimes(3));
  expect(mocks.handle.mock.calls.at(-1)?.[0]).toEqual(new Uint8Array([0x21, 1]));
  expect(decode(mocks.seal.mock.calls.at(-1)![1]).body).toMatchObject({ case: 'timeSync', value: {
    roundId: 7, hostSendNs: 9007199254740999n, deviceReceiveNs: 123456789n, deviceClockId: 10n,
  } });
});
it('retains only the newest observation before sealing', async () => {
  await accept();
  for (let sequence = 1n; sequence <= 10n; ++sequence) client.send(envelope({ case: 'pose2dFrame', value: create(Pose2DFrameSchema, { sequence }) }));
  await vi.waitFor(() => expect(mocks.seal).toHaveBeenCalledTimes(3));
  expect(mocks.seal.mock.calls[2][0]).toBe('unreliable');
  expect(decode(mocks.seal.mock.calls[2][1]).body).toMatchObject({ case: 'pose2dFrame', value: { sequence: 10n } });
});
it('stops on rejected approval', async () => {
  await vi.waitFor(() => expect(mocks.start).toHaveBeenCalled());
  mocks.actions = [{ type: 'Closed', reason: 'rejected' }]; mocks.receive!(new Uint8Array([0x20, 0]), 1n);
  await vi.waitFor(() => expect(mocks.stopped).toHaveBeenCalled());
  expect(ready).not.toHaveBeenCalled(); expect(client.ready).toBe(false);
});
it('fails closed when the accepted resume record cannot be saved', async () => {
  await vi.waitFor(() => expect(mocks.start).toHaveBeenCalled());
  mocks.store.mockRejectedValueOnce(new Error('Storage unavailable'));
  mocks.actions = [{ type: 'Accepted', deviceId: record.deviceId, resume: record }];
  mocks.receive!(new Uint8Array([0x20, 0]), 1n);
  await vi.waitFor(() => expect(mocks.stopped).toHaveBeenCalled());
  expect(ready).not.toHaveBeenCalled(); expect(client.ready).toBe(false);
  expect(mocks.seal).not.toHaveBeenCalled();
});
it('waits for a pending save on forget without accepting after close', async () => {
  await vi.waitFor(() => expect(mocks.start).toHaveBeenCalled());
  let saved!: () => void;
  mocks.store.mockImplementationOnce(() => new Promise<void>(resolve => { saved = resolve; }));
  mocks.actions = [{ type: 'Accepted', deviceId: record.deviceId, resume: record }];
  mocks.receive!(new Uint8Array([0x20, 0]), 1n);
  await vi.waitFor(() => expect(mocks.store).toHaveBeenCalled());
  client.close();
  let settled = false;
  const waiting = client.settled().then(() => { settled = true; });
  await Promise.resolve(); expect(settled).toBe(false);
  saved(); await waiting;
  expect(client.ready).toBe(false); expect(ready).not.toHaveBeenCalled();
});
it('renews expired authenticated sessions through transport backoff', async () => {
  await accept();
  mocks.actions = [{ type: 'Closed', reason: 'expired' }];
  mocks.receive!(new Uint8Array([0x22, 0]), 1n);
  await vi.waitFor(() => expect(mocks.reconnect).toHaveBeenCalledOnce());
});
it('uses a new authenticated link and fresh session on reconnect', async () => {
  await accept(); const session = client.sessionId;
  mocks.disconnected!(); expect(client.ready).toBe(false);
  mocks.connected!();
  await vi.waitFor(() => expect(mocks.resume).toHaveBeenCalledTimes(2));
  mocks.actions = [{ type: 'Accepted', deviceId: record.deviceId, resume: record }];
  mocks.receive!(new Uint8Array([0x20, 0]), 1n);
  await vi.waitFor(() => expect(ready).toHaveBeenCalledTimes(2));
  expect(client.sessionId).not.toBe(session);
});

const rotated = { ...record, room: 'b'.repeat(22), signalingSecret: Buffer.from(new Uint8Array(32).fill(9)).toString('base64url') };
it('passes the stored secret to transport and persists a rotation before rebuilding its session', async () => {
  expect(mocks.secret).toEqual(new Uint8Array(32).fill(3));
  await accept();
  let saved!: () => void;
  mocks.store.mockImplementationOnce(() => new Promise<void>(resolve => { saved = resolve; }));
  mocks.actions = [{ type: 'SignalingSecretRotated', resume: rotated }];
  mocks.receive!(new Uint8Array([0, 0x23, 2]), 1n);
  await vi.waitFor(() => expect(mocks.store).toHaveBeenCalledTimes(2));
  expect(mocks.store).toHaveBeenLastCalledWith('write', expect.objectContaining({ resume: rotated }));
  expect(client.ready).toBe(false);
  expect(client.send(envelope({ case: 'timeSync', value: create(TimeSyncSchema) }))).toBe(false);
  expect(mocks.rotate).not.toHaveBeenCalled();
  saved();
  await vi.waitFor(() => expect(mocks.rotate).toHaveBeenCalledWith(rotated.room, new Uint8Array(32).fill(9)));
  mocks.actions = []; mocks.connected!();
  await vi.waitFor(() => expect(mocks.resume).toHaveBeenCalledTimes(2));
  expect(mocks.resume.mock.calls.at(-1)?.[1]).toEqual(rotated);
});
it('closes without changing transport credentials when saving a rotation fails', async () => {
  await accept();
  mocks.store.mockRejectedValueOnce(new Error('Storage unavailable'));
  mocks.actions = [{ type: 'SignalingSecretRotated', resume: rotated }];
  mocks.receive!(new Uint8Array([0, 0x23, 2]), 1n);
  await vi.waitFor(() => expect(mocks.stopped).toHaveBeenCalled());
  expect(mocks.rotate).not.toHaveBeenCalled(); expect(client.ready).toBe(false);
});
it('retains the durable new identity when disconnect races a rotation save', async () => {
  await accept();
  let saved!: () => void;
  mocks.store.mockImplementationOnce(() => new Promise<void>(resolve => { saved = resolve; }));
  mocks.actions = [{ type: 'SignalingSecretRotated', resume: rotated }];
  mocks.receive!(new Uint8Array([0, 0x23, 2]), 1n);
  await vi.waitFor(() => expect(mocks.store).toHaveBeenCalledTimes(2));
  mocks.disconnected!(); mocks.connected!();
  expect(mocks.rotate).not.toHaveBeenCalled();
  saved();
  await vi.waitFor(() => expect(mocks.rotate).toHaveBeenCalledOnce());
  mocks.actions = []; mocks.connected!();
  await vi.waitFor(() => expect(mocks.resume).toHaveBeenCalledTimes(2));
  expect(mocks.resume.mock.calls.at(-1)?.[1]).toEqual(rotated);
  expect(client.ready).toBe(false);
});
it('waits for rotation persistence during forget and never reconnects after close', async () => {
  await accept();
  let saved!: () => void;
  mocks.store.mockImplementationOnce(() => new Promise<void>(resolve => { saved = resolve; }));
  mocks.actions = [{ type: 'SignalingSecretRotated', resume: rotated }];
  mocks.receive!(new Uint8Array([0, 0x23, 2]), 1n);
  await vi.waitFor(() => expect(mocks.store).toHaveBeenCalledTimes(2));
  client.close();
  let settled = false;
  const waiting = client.settled().then(() => { settled = true; });
  await Promise.resolve(); expect(settled).toBe(false);
  saved(); await waiting;
  expect(mocks.rotate).not.toHaveBeenCalled(); expect(client.ready).toBe(false);
});

it('stops an old-secret retry when disconnect races a failed rotation save', async () => {
  await accept();
  let failed!: (error: Error) => void;
  mocks.store.mockImplementationOnce(() => new Promise<void>((_resolve, reject) => { failed = reject; }));
  mocks.actions = [{ type: 'SignalingSecretRotated', resume: rotated }];
  mocks.receive!(new Uint8Array([0, 0x23, 2]), 1n);
  await vi.waitFor(() => expect(mocks.store).toHaveBeenCalledTimes(2));
  mocks.disconnected!(); mocks.connected!();
  failed(new Error('Storage unavailable'));
  await vi.waitFor(() => expect(mocks.stopped).toHaveBeenCalled());
  expect(mocks.rotate).not.toHaveBeenCalled(); expect(client.ready).toBe(false);
  expect(mocks.resume).toHaveBeenCalledOnce();
});
