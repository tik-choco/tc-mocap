import { readFileSync } from 'node:fs';
import { webcrypto } from 'node:crypto';
import { beforeAll, expect, test, vi } from 'vitest';
import { base64url, deriveSignaling, deviceId, hmac, sas, unbase64url } from './crypto';
import { inviteToUrl, makeResumeRecord, parseInvite, parseResumeRecord } from '../link';

beforeAll(() => vi.stubGlobal('crypto', webcrypto));
const v = JSON.parse(readFileSync(new URL('../../../../specs/test-vectors/pairing-v2.json', import.meta.url), 'utf8'));
const bytes = (name: string) => Uint8Array.from(Buffer.from(v[name], 'hex'));

test('pairing v2 fixture agrees on private signaling, SAS, identity and fragment-only invitation', async () => {
  expect(v.version).toBe(2);
  const secret = bytes('signalingSecret'), publicKey = bytes('devicePublicKey');
  expect(await deriveSignaling(secret)).toEqual({ psk: v.pskB64url, room: v.room });
  expect(await deviceId(publicKey)).toBe(v.deviceId);
  expect(await sas(bytes('th3'))).toBe(v.sas);
  expect(await hmac(bytes('token'), bytes('th3'))).toEqual(bytes('pairMac'));
  const invite = await parseInvite(v.inviteUrl, v.now);
  expect(invite.signalingSecret).toEqual(secret);
  expect(await inviteToUrl(invite, 'https://example.com/pwa', v.now)).toBe(v.inviteUrl);
  const record = await makeResumeRecord(invite, publicKey);
  expect(record.version).toBe(2);
  expect(record.signalingSecret).toBe(base64url(secret));
  expect(unbase64url(record.signalingSecret, 32)).toEqual(secret);
  expect(await parseResumeRecord(record, publicKey)).toEqual(record);
  expect(JSON.stringify(record)).not.toContain('token');
});
