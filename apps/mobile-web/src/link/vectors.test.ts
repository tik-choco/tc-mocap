import { readFileSync } from 'node:fs';
import { createHash, createHmac, hkdfSync, webcrypto } from 'node:crypto';
import { beforeAll, expect, it, vi } from 'vitest';
import { deriveSignaling, deviceId, hmac, sas, sha256, text, verify } from './crypto';
import { transcriptInput } from './index';

beforeAll(() => vi.stubGlobal('crypto', webcrypto));
const v = JSON.parse(readFileSync(new URL('../../../../specs/test-vectors/pairing-v2.json', import.meta.url), 'utf8'));
const bytes = (field: string) => Uint8Array.from(Buffer.from(v[field], 'hex'));
const hex = (value: Uint8Array) => Buffer.from(value).toString('hex');

it('independently verifies every v2 transcript, pin, nonce, signature, token MAC and SAS', async () => {
  expect(v.version).toBe(2); expect(v.description).toContain('Synthetic, non-production');
  const ch = bytes('clientHello'), sh = bytes('serverUnsigned');
  expect(ch.slice(0, 4)).toEqual(new Uint8Array([0, 1, 2, 0]));
  expect(ch.slice(4, 69)).toEqual(bytes('devicePublicKey'));
  expect(ch.slice(69, 101)).toEqual(bytes('nonceC'));
  expect(ch.length).toBe(102 + ch[101]);
  expect(new TextDecoder('utf-8', { fatal: true }).decode(ch.slice(102))).toBe(v.label);
  expect(sh.length).toBe(100);
  expect(sh.slice(0, 3)).toEqual(new Uint8Array([0, 2, 2]));
  expect(sh.slice(3, 68)).toEqual(bytes('pcPublicKey'));
  expect(sh.slice(68)).toEqual(bytes('nonceS'));
  const prefix = (x: Uint8Array) => { const l = Buffer.alloc(2); l.writeUInt16BE(x.length); return Buffer.concat([l, x]); };
  const input = Buffer.concat([Buffer.from('tc-mocap link v2'), prefix(text(v.room)), prefix(text(v.pcPeerId)), prefix(text(v.devicePeerId)), ch, sh]);
  expect(hex(transcriptInput(v.room, v.pcPeerId, v.devicePeerId, ch, sh))).toBe(input.toString('hex'));
  expect(createHash('sha256').update(input).digest('hex')).toBe(v.th2);
  expect(hex(await sha256(input))).toBe(v.th2);
  expect(hex(await sha256(bytes('th2'), bytes('serverSignature')))).toBe(v.th3);
  expect(await verify(bytes('pcPublicKey'), bytes('th2'), bytes('serverSignature'))).toBe(true);
  expect(await verify(bytes('devicePublicKey'), bytes('th3'), bytes('clientSignature'))).toBe(true);
  expect(await verify(bytes('pcPublicKey'), bytes('th3'), bytes('serverSignature'))).toBe(false);
  expect(createHmac('sha256', bytes('token')).update(bytes('th3')).digest('hex')).toBe(v.pairMac);
  expect(hex(await hmac(bytes('token'), bytes('th3')))).toBe(v.pairMac);
  const digest = createHash('sha256').update('sas').update(bytes('th3')).digest();
  expect((digest.readUInt32BE(0) % 1_000_000).toString().padStart(6, '0')).toBe(v.sas);
  expect(await sas(bytes('th3'))).toBe(v.sas);
  expect(await deviceId(bytes('devicePublicKey'))).toBe(v.deviceId);
});

it('independently verifies private signaling derivation and signed status/rotation controls', async () => {
  expect(Buffer.from(hkdfSync('sha256', bytes('signalingSecret'), new Uint8Array(), 'tc-mocap mistlib psk v2', 32)).toString('hex')).toBe(v.psk);
  expect(await deriveSignaling(bytes('signalingSecret'))).toEqual({ psk: v.pskB64url, room: v.room });
  for (const name of ['pendingControl', 'acceptedControl', 'rejectedControl', 'closeControl']) {
    const control = bytes(name);
    expect(control.length).toBe(68);
    expect(control[0]).toBe(0); expect(control[2]).toBe(2);
    const domain = control[1] === 0x20 ? 'tc-mocap status v2' : 'tc-mocap close v2';
    const digest = await sha256(text(domain), bytes('th3'), control.slice(3, 4));
    expect(await verify(bytes('pcPublicKey'), digest, control.slice(4))).toBe(true);
  }
  const rotation = bytes('rotationControl');
  expect(rotation.length).toBe(99);
  expect(rotation.slice(0, 3)).toEqual(new Uint8Array([0, 0x23, 2]));
  expect(rotation.slice(3, 35)).toEqual(bytes('rotatedSignalingSecret'));
  expect(await verify(bytes('pcPublicKey'), await sha256(text('tc-mocap rotate v2'), bytes('th3'), rotation.slice(3, 35)), rotation.slice(35))).toBe(true);
  expect((await deriveSignaling(bytes('rotatedSignalingSecret'))).room).toBe(v.rotatedRoom);
});

