import { webcrypto } from 'node:crypto';
import { beforeAll, expect, it, vi } from 'vitest';
import { concat, deriveSignaling, deviceId, hmac, sas, sha256, sign, text, verify } from './crypto';
import { DeviceLink, transcriptInput, type Action } from './index';
import { inviteToUrl, parseInvite, parseResumeRecord, type Invite } from './invite';
import { MAX_PLAINTEXT } from './records';

beforeAll(() => vi.stubGlobal('crypto', webcrypto));
const NOW = 1_800_000_000;
const identity = () => crypto.subtle.generateKey({ name: 'ECDSA', namedCurve: 'P-256' }, false, ['sign', 'verify']);
function sent(actions: Action[]): Uint8Array {
  const action = actions.find(action => action.type === 'Send');
  if (!action || action.type !== 'Send') throw new Error('missing send');
  return action.bytes;
}
async function setup() {
  const pc = await identity(), device = await identity();
  const signalingSecret = new Uint8Array(32).fill(3);
  const invite: Invite = { room: (await deriveSignaling(signalingSecret)).room, signalingSecret, pcPeerId: 'pc_peer',
    pcPublicKey: new Uint8Array(await crypto.subtle.exportKey('raw', pc.publicKey)), token: new Uint8Array(32).fill(7), expiresAt: NOW + 120 };
  const link = await DeviceLink.pair(device, invite, 'device_peer', 'camera');
  return { pc, device, invite, link };
}
/** Independent PC authentication mock; data records are exact protobuf bytes. */
async function handshake(link: DeviceLink, pc: CryptoKeyPair, invite: Invite, purpose = 0) {
  const ch = sent(await link.start(NOW));
  expect(ch.slice(0, 4)).toEqual(new Uint8Array([0, 1, 2, purpose]));
  const unsigned = concat(new Uint8Array([0, 2, 2]), invite.pcPublicKey, new Uint8Array(32).fill(11));
  const th2 = await sha256(transcriptInput(invite.room, invite.pcPeerId, 'device_peer', ch, unsigned));
  const signature = await sign(pc.privateKey, th2), th3 = await sha256(th2, signature);
  const serverHello = concat(unsigned, signature);
  const cf = sent(await link.handle(serverHello, NOW));
  expect(cf.length).toBe(purpose === 0 ? 99 : 67);
  expect(await verify(ch.slice(4, 69), th3, cf.slice(3, 67))).toBe(true);
  if (purpose === 0) expect(cf.slice(67)).toEqual(await hmac(invite.token, th3));
  const control = async (kind: number, value: number, signer = pc) => {
    const domain = kind === 0x20 ? 'tc-mocap status v2' : 'tc-mocap close v2';
    return concat(new Uint8Array([0, kind, 2, value]), await sign(signer.privateKey, await sha256(text(domain), th3, new Uint8Array([value]))));
  };
  const rotation = async (secret: Uint8Array, signer = pc) => concat(new Uint8Array([0, 0x23, 2]), secret,
    await sign(signer.privateKey, await sha256(text('tc-mocap rotate v2'), th3, secret)));
  return { ch, cf, th3, serverHello, control, rotation };
}
async function accepted() {
  const s = await setup(), session = await handshake(s.link, s.pc, s.invite);
  expect(await s.link.handle(await session.control(0x20, 1), NOW)).toEqual([
    { type: 'PairingPending', deviceId: await deviceId(session.ch.slice(4, 69)), sas: await sas(session.th3), label: 'camera' }]);
  const action = (await s.link.handle(await session.control(0x20, 0), NOW))[0];
  if (action.type !== 'Accepted') throw new Error('not accepted');
  return { ...s, ...session, resume: action.resume };
}

it('pairs, requires approval, preserves both channel payloads and resumes with fresh nonces and the same pin', async () => {
  const s = await accepted(), payload = new Uint8Array([8, 1, 16, 1]);
  for (const delivery of ['reliable', 'unreliable'] as const) {
    expect(await s.link.seal(delivery, payload, NOW)).toEqual(payload);
    expect(await s.link.handleOn(delivery, payload, NOW)).toEqual([{ type: 'Deliver', plaintext: payload }]);
  }
  const resumed = await DeviceLink.resume(s.device, s.resume, 'device_peer');
  const h = await handshake(resumed, s.pc, s.invite, 1);
  expect(h.ch.slice(69, 101)).not.toEqual(s.ch.slice(69, 101));
  expect((await resumed.handle(await h.control(0x20, 0), NOW))[0].type).toBe('Accepted');
  const actions = await resumed.close(NOW);
  expect(actions.map(action => action.type)).toEqual(['Send', 'Closed']);
  const close = sent(actions);
  expect(await verify(s.ch.slice(4, 69), await sha256(text('tc-mocap close v2'), h.th3, new Uint8Array([0])), close.slice(4))).toBe(true);
});
it('rejects wrong PC signatures, pin replacement, nonce tampering and old handshake replay', async () => {
  const wrong = await setup(), stranger = await identity();
  await expect(handshake(wrong.link, stranger, wrong.invite)).rejects.toThrow('missing send');
  for (const mutate of [3, 68, 100]) {
    const s = await setup(), ch = sent(await s.link.start(NOW));
    const unsigned = concat(new Uint8Array([0, 2, 2]), s.invite.pcPublicKey, new Uint8Array(32));
    const digest = await sha256(transcriptInput(s.invite.room, 'pc_peer', 'device_peer', ch, unsigned));
    const message = concat(unsigned, await sign(s.pc.privateKey, digest)); message[mutate] ^= 1;
    expect(await s.link.handle(message, NOW)).toEqual([{ type: 'Closed', reason: 'authentication' }]);
  }
  const s = await accepted(), resumed = await DeviceLink.resume(s.device, s.resume, 'device_peer');
  await resumed.start(NOW);
  expect(await resumed.handle(s.serverHello, NOW)).toEqual([{ type: 'Closed', reason: 'authentication' }]);
});
it('binds the handshake to room and both peer ids', async () => {
  for (const field of ['room', 'pcPeer', 'devicePeer']) {
    const s = await setup(), ch = sent(await s.link.start(NOW));
    const unsigned = concat(new Uint8Array([0, 2, 2]), s.invite.pcPublicKey, new Uint8Array(32));
    const digest = await sha256(transcriptInput(field === 'room' ? 'x'.repeat(22) : s.invite.room,
      field === 'pcPeer' ? 'wrong' : 'pc_peer', field === 'devicePeer' ? 'wrong' : 'device_peer', ch, unsigned));
    expect(await s.link.handle(concat(unsigned, await sign(s.pc.privateKey, digest)), NOW)).toEqual([{ type: 'Closed', reason: 'authentication' }]);
  }
});
it('never delivers or seals application data before approval and rejects skipping pending', async () => {
  for (const mode of ['incoming', 'outgoing', 'skip'] as const) {
    const s = await setup(), h = await handshake(s.link, s.pc, s.invite);
    if (mode === 'skip') {
      expect(await s.link.handle(await h.control(0x20, 0), NOW)).toEqual([{ type: 'Closed', reason: 'protocol' }]); continue;
    }
    await s.link.handle(await h.control(0x20, 1), NOW);
    if (mode === 'incoming') expect(await s.link.handle(text('secret'), NOW)).toEqual([{ type: 'Closed', reason: 'protocol' }]);
    else {
      await expect(s.link.seal('reliable', text('secret'), NOW)).rejects.toThrow('not_ready');
      expect((await s.link.handle(await h.control(0x20, 0), NOW))[0].type).toBe('Accepted');
    }
  }
});
it('authenticates pending/accepted/rejected/revoked statuses and forbids unreliable controls', async () => {
  for (const mode of ['tamper', 'stranger', 'unreliable']) {
    const s = await setup(), h = await handshake(s.link, s.pc, s.invite);
    const msg = await h.control(0x20, 1, mode === 'stranger' ? await identity() : s.pc);
    if (mode === 'tamper') msg[3] = 0;
    expect(await s.link.handleOn(mode === 'unreliable' ? 'unreliable' : 'reliable', msg, NOW)).toEqual([
      { type: 'Closed', reason: mode === 'unreliable' ? 'protocol' : 'authentication' }]);
  }
  const reject = await setup(), h = await handshake(reject.link, reject.pc, reject.invite);
  expect(await reject.link.handle(await h.control(0x20, 2), NOW)).toEqual([{ type: 'Closed', reason: 'rejected' }]);
  const revoke = await accepted();
  expect(await revoke.link.handle(await revoke.control(0x22, 4), NOW)).toEqual([{ type: 'Closed', reason: 'revoked' }]);
});
it('accepts a signed rotation once, returns the new secret and blocks old-session application data', async () => {
  const s = await accepted(), secret = new Uint8Array(32).fill(33);
  const rotation = await s.rotation(secret);
  const action = (await s.link.handle(rotation, NOW))[0];
  if (action.type !== 'SignalingSecretRotated') throw new Error('no rotation');
  expect(action.resume.room).toBe((await deriveSignaling(secret)).room);
  expect(action.resume.pcPublicKey).toBe(s.resume.pcPublicKey);
  expect(action.resume.deviceId).toBe(s.resume.deviceId);
  expect(await parseResumeRecord(action.resume, s.ch.slice(4, 69))).toEqual(action.resume);
  await expect(s.link.seal('reliable', text('blocked'), NOW)).rejects.toThrow('not_ready');
  const resumed = await DeviceLink.resume(s.device, action.resume, 'device_peer');
  const h = await handshake(resumed, s.pc, { ...s.invite, signalingSecret: secret, room: action.resume.room }, 1);
  expect((await resumed.handle(await h.control(0x20, 0), NOW))[0].type).toBe('Accepted');
  expect(await s.link.handle(rotation, NOW)).toEqual([{ type: 'Closed', reason: 'protocol' }]);
});
it('rejects rotation before approval, from a different key or with changed secret', async () => {
  for (const mode of ['pending', 'stranger', 'tamper']) {
    const s = mode === 'pending' ? await setup() : await accepted();
    const h = 'rotation' in s ? s : await handshake(s.link, s.pc, s.invite);
    const msg = await h.rotation(new Uint8Array(32).fill(33), mode === 'stranger' ? await identity() : s.pc);
    if (mode === 'tamper') msg[3] ^= 1;
    expect(await s.link.handle(msg, NOW)).toEqual([{ type: 'Closed', reason: mode === 'pending' ? 'protocol' : 'authentication' }]);
  }
});
it('allows the complete 65536 byte payload with no record bytes or counters and bounds both directions', async () => {
  const s = await accepted(), payload = new Uint8Array(MAX_PLAINTEXT); payload[0] = 8;
  expect((await s.link.seal('reliable', payload, NOW)).length).toBe(65536);
  expect((await s.link.handleOn('unreliable', payload, NOW))[0]).toEqual({ type: 'Deliver', plaintext: payload });
  expect(await Promise.all([s.link.seal('unreliable', text('a'), NOW), s.link.seal('unreliable', text('b'), NOW)])).toEqual([text('a'), text('b')]);
  await expect(s.link.seal('reliable', new Uint8Array(65537), NOW)).rejects.toThrow('too_large');
  for (const invalid of [new Uint8Array(), new Uint8Array([0])]) await expect(s.link.seal('reliable', invalid, NOW)).rejects.toThrow('protocol');
  expect(await s.link.seal('reliable', text('still ready'), NOW)).toEqual(text('still ready'));
  expect(await s.link.handle(new Uint8Array(65537), NOW)).toEqual([{ type: 'Closed', reason: 'protocol' }]);
});
it('rejects oversized input before copying and checks expiry first', async () => {
  const s = await accepted(), expired = await accepted(), input = new Uint8Array(65537);
  const copy = vi.spyOn(Uint8Array.prototype, 'set');
  try {
    expect(await s.link.handle(input, NOW)).toEqual([{ type: 'Closed', reason: 'protocol' }]);
    expect(await expired.link.handle(input, NOW + 3600)).toEqual([{ type: 'Closed', reason: 'expired' }]);
    expect(copy).not.toHaveBeenCalled();
  } finally { copy.mockRestore(); }
});
it('rejects v1, garbage, truncated handshake, replayed start and backward time', async () => {
  for (const input of [new Uint8Array(), new Uint8Array([2, 1]), new Uint8Array([0, 2, 1]), new Uint8Array(65537)]) {
    const s = await setup(); await s.link.start(NOW);
    expect(await s.link.handle(input, NOW)).toEqual([{ type: 'Closed', reason: 'protocol' }]);
  }
  const repeated = await setup(); await repeated.link.start(NOW);
  expect(await repeated.link.start(NOW)).toEqual([{ type: 'Closed', reason: 'protocol' }]);
  const backward = await accepted();
  expect(await backward.link.tick(NOW - 1)).toEqual([{ type: 'Closed', reason: 'expired' }]);
});
it('enforces invite, handshake, pending and accepted deadlines', async () => {
  const expired = await setup(); expect(await expired.link.start(NOW + 120)).toEqual([{ type: 'Closed', reason: 'expired' }]);
  const handshakeTimeout = await setup(); await handshakeTimeout.link.start(NOW);
  expect(await handshakeTimeout.link.tick(NOW + 10)).toEqual([{ type: 'Closed', reason: 'expired' }]);
  const s = await setup(), h = await handshake(s.link, s.pc, s.invite); await s.link.handle(await h.control(0x20, 1), NOW);
  expect(await s.link.tick(NOW + 120)).toEqual([{ type: 'Closed', reason: 'expired' }]);
  const ready = await accepted(); expect(await ready.link.tick(NOW + 3600)).toEqual([{ type: 'Closed', reason: 'expired' }]);
});
it('strictly validates v2 fragments, secret-bound resume records and nonextractable signing keys', async () => {
  const s = await setup(), url = await inviteToUrl(s.invite, 'https://example.com/app', NOW);
  expect(await parseInvite(url, NOW)).toEqual(s.invite);
  for (const invalid of [url.replace('v=2', 'v=1'), url + '&v=2', url.replace('pc_peer', 'pc%5Fpeer'), url.replace('#', '?q=x#'),
    url.replace('https:', 'http:'), url.replace('v=2&s=', 's='), url.replace('e=', 'extra='), url.replace('&p=', '&r=abcd&p=')]) await expect(parseInvite(invalid, NOW)).rejects.toThrow();
  await expect(parseInvite(url, NOW + 120)).rejects.toThrow('expired');
  for (const base of ['https://example.com:0', 'https://example.com:65536', 'https://-example.com', 'https://example..com',
    'https://example.com\\x', 'https://例.example', 'https://example.com/ x', 'https://user@example.com', 'https://[::1]']) await expect(inviteToUrl(s.invite, base, NOW)).rejects.toThrow();
  await expect(inviteToUrl({ ...s.invite, room: 'x'.repeat(22) }, 'https://example.com', NOW)).rejects.toThrow();
  const ready = await accepted(), pub = ready.ch.slice(4, 69);
  expect(JSON.stringify(ready.resume)).not.toContain('token');
  for (const bad of [{ ...ready.resume, deviceId: '01' }, { ...ready.resume, token: 'secret' }, { ...ready.resume, room: 'x'.repeat(22) }])
    await expect(parseResumeRecord(bad, pub)).rejects.toThrow();
  await expect(parseResumeRecord({ version: 1 }, pub)).rejects.toThrow('再ペアリングが必要です');
  const extractable = await crypto.subtle.generateKey({ name: 'ECDSA', namedCurve: 'P-256' }, true, ['sign', 'verify']);
  await expect(DeviceLink.pair(extractable, s.invite, 'device_peer')).rejects.toThrow('invalid_identity');
  await expect(DeviceLink.pair(s.device, s.invite, 'device_peer', '\n')).rejects.toThrow('invalid_label');
});
