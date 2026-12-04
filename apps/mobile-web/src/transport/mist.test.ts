import { Delivery, MistEvent } from '@tik-choco/mistlib';
import { webcrypto } from 'node:crypto';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';
import { MistTransport, MIST_CONFIG, makeMistConfig, verifyConfig } from './mist';
import { deriveSignaling } from '../link/crypto';
const mocks = vi.hoisted(() => ({ init: vi.fn(), config: vi.fn(), join: vi.fn(), leave: vi.fn(), send: vi.fn(),
  json: '', event: undefined as undefined | ((type: number, from: string, data: unknown, room: string) => void) }));
vi.mock('@tik-choco/mistlib', async importOriginal => ({
  ...await importOriginal<typeof import('@tik-choco/mistlib')>(), default: mocks.init,
  init_with_config: (id: string, json: string) => { mocks.json = json; return mocks.config(id, json); },
  get_config: () => mocks.json, join_room: mocks.join, leave_room_async: mocks.leave,
  register_event_callback: (callback: typeof mocks.event) => { mocks.event = callback; }, send_message_in_room: mocks.send }));
let transport: MistTransport, room: string, psk: string;
let receive: ReturnType<typeof vi.fn>, connected: ReturnType<typeof vi.fn>, disconnected: ReturnType<typeof vi.fn>;
const secret = new Uint8Array(32).fill(4);
beforeEach(async () => {
  vi.useFakeTimers(); vi.stubGlobal('crypto', webcrypto); vi.clearAllMocks(); mocks.config.mockReturnValue(true);
  mocks.leave.mockResolvedValue(undefined);
  ({ room, psk } = await deriveSignaling(secret));
  receive = vi.fn(); connected = vi.fn(); disconnected = vi.fn();
  transport = new MistTransport(room, 'pc', vi.fn(), connected, receive, disconnected, secret);
  await transport.start();
});
afterEach(() => { transport.stop(); vi.useRealTimers(); vi.unstubAllGlobals(); });
it('uses Nostr auto mode, the private derived PSK and empty ICE', () => {
  const config = JSON.parse(mocks.config.mock.calls[0][1]);
  expect(config.iceServers).toEqual([]);
  expect(config.signaling.mode).toBe('nostr_auto');
  expect(config.signaling.nostr).toMatchObject({ relays: [], inviteSalt: 'tc-mocap-v2', inviteCode: psk });
  expect(config.signaling.nostr.inviteCode).not.toContain('public');
  expect(() => verifyConfig(JSON.stringify(config), psk)).not.toThrow();
  for (const invalid of [{ ...config, iceServers: [{ urls: ['stun:example.com'] }] },
    { ...config, signaling: { ...config.signaling, mode: 'nostr' } },
    { ...config, storageSpatialDecayEnabled: true }, makeMistConfig('x'.repeat(43)), MIST_CONFIG, {}])
    expect(() => verifyConfig(JSON.stringify(invalid), psk)).toThrow();
  expect(() => makeMistConfig('public')).toThrow();
});
it('filters every unpinned peer and wrong room before the link', () => {
  mocks.event!(MistEvent.PeerConnected, 'other', null, room); expect(connected).not.toHaveBeenCalled();
  mocks.event!(MistEvent.PeerConnected, 'pc', null, 'other'); expect(connected).not.toHaveBeenCalled();
  mocks.event!(MistEvent.PeerConnected, 'pc', null, room); expect(connected).toHaveBeenCalledOnce();
  mocks.event!(MistEvent.Raw, 'other', new Uint8Array([1]), room); expect(receive).not.toHaveBeenCalled();
  mocks.event!(MistEvent.Raw, 'pc', new Uint8Array(65537), room); expect(receive).not.toHaveBeenCalled();
  mocks.event!(MistEvent.Raw, 'pc', new Uint8Array([1]), room); expect(receive).toHaveBeenCalledOnce();
});
it('sends latest-wins observations and reliable controls exclusively to the pinned PC', async () => {
  mocks.event!(MistEvent.PeerConnected, 'pc', null, room);
  transport.send('unreliable', new Uint8Array([1])); transport.send('unreliable', new Uint8Array([2]));
  transport.send('reliable', new Uint8Array([3]));
  expect(mocks.send).toHaveBeenCalledWith(room, 'pc', new Uint8Array([3]), Delivery.Reliable);
  await vi.advanceTimersByTimeAsync(1);
  expect(mocks.send).toHaveBeenCalledWith(room, 'pc', new Uint8Array([2]), Delivery.Unreliable);
  expect(mocks.send).toHaveBeenCalledTimes(2);
  expect(transport.send('reliable', new Uint8Array(65537))).toBe(false);
  expect(transport.send('reliable', new Uint8Array())).toBe(false);
});
it('backs off, awaits session teardown and discards observations on disconnect', async () => {
  mocks.event!(MistEvent.PeerConnected, 'pc', null, room); transport.send('unreliable', new Uint8Array([1]));
  let finish!: () => void;
  mocks.leave.mockImplementationOnce(() => new Promise<void>(resolve => { finish = resolve; }));
  mocks.event!(MistEvent.PeerDisconnected, 'pc', null, room);
  expect(mocks.leave).toHaveBeenCalledWith(room);
  expect(transport.send('reliable', new Uint8Array([1]))).toBe(false);
  await vi.advanceTimersByTimeAsync(500);
  expect(mocks.init).toHaveBeenCalledOnce();
  finish(); await vi.waitFor(() => expect(mocks.init).toHaveBeenCalledTimes(2));
  expect(mocks.send).not.toHaveBeenCalled();
});
it('rebuilds the room and PSK only after complete teardown and ignores old-session callbacks', async () => {
  mocks.event!(MistEvent.PeerConnected, 'pc', null, room);
  const oldEvent = mocks.event!, nextSecret = new Uint8Array(32).fill(9), next = await deriveSignaling(nextSecret);
  let finish!: () => void;
  mocks.leave.mockImplementationOnce(() => new Promise<void>(resolve => { finish = resolve; }));
  transport.rotate(next.room, nextSecret);
  expect(disconnected).toHaveBeenCalledOnce();
  oldEvent(MistEvent.Raw, 'pc', new Uint8Array([1]), room);
  expect(receive).not.toHaveBeenCalled();
  await vi.advanceTimersByTimeAsync(500);
  expect(mocks.config).toHaveBeenCalledOnce();
  finish(); await vi.waitFor(() => expect(mocks.config).toHaveBeenCalledTimes(2));
  expect(mocks.join).toHaveBeenLastCalledWith(next.room);
  expect(JSON.parse(mocks.config.mock.calls[1][1]).signaling.nostr.inviteCode).toBe(next.psk);
  oldEvent(MistEvent.PeerConnected, 'pc', null, room); expect(connected).toHaveBeenCalledOnce();
  mocks.event!(MistEvent.PeerConnected, 'pc', null, next.room); expect(connected).toHaveBeenCalledTimes(2);
});
it('cancels a pending reconnect when stopped', async () => {
  transport.reconnect(); transport.stop();
  await vi.advanceTimersByTimeAsync(1000);
  expect(mocks.config).toHaveBeenCalledOnce();
  expect(transport.send('reliable', new Uint8Array([1]))).toBe(false);
});
it('fails closed after teardown rejects and never initializes a replacement session', async () => {
  mocks.event!(MistEvent.PeerConnected, 'pc', null, room);
  mocks.leave.mockRejectedValueOnce(new Error('teardown failed'));
  const next = await deriveSignaling(new Uint8Array(32).fill(9));
  transport.rotate(next.room, new Uint8Array(32).fill(9));
  await vi.advanceTimersByTimeAsync(500);
  expect(mocks.config).toHaveBeenCalledOnce();
  await vi.advanceTimersByTimeAsync(30_000);
  expect(mocks.config).toHaveBeenCalledOnce();
  expect(transport.send('reliable', new Uint8Array([1]))).toBe(false);
});
it('never initializes a public/default namespace when no secret or the wrong room is supplied', async () => {
  transport.stop(); mocks.config.mockClear();
  transport = new MistTransport(room, 'pc', vi.fn(), connected, receive, disconnected);
  await transport.start(); expect(mocks.config).not.toHaveBeenCalled();
  transport.stop();
  transport = new MistTransport('x'.repeat(22), 'pc', vi.fn(), connected, receive, disconnected, secret);
  await transport.start(); expect(mocks.config).not.toHaveBeenCalled();
});
