import { hkdfSync, webcrypto } from 'node:crypto';
import { beforeAll, expect, it, vi } from 'vitest';
import { base64url, deriveSignaling, unbase64url } from './crypto';

beforeAll(() => vi.stubGlobal('crypto', webcrypto));
it('derives separate private signaling PSK and room with independent HKDF', async () => {
  const secret = Uint8Array.from({ length: 32 }, (_, i) => i);
  const psk = Buffer.from(hkdfSync('sha256', secret, new Uint8Array(), 'tc-mocap mistlib psk v2', 32)).toString('base64url');
  const room = Buffer.from(hkdfSync('sha256', secret, new Uint8Array(), 'tc-mocap room v2', 32)).toString('base64url').slice(0, 22);
  expect(await deriveSignaling(secret)).toEqual({ psk, room });
  expect(psk.slice(0, 22)).not.toBe(room);
  expect(await deriveSignaling(new Uint8Array(32).fill(4))).not.toEqual({ psk, room });
  await expect(deriveSignaling(new Uint8Array(31))).rejects.toThrow();
});
it('rejects noncanonical base64url and wrong lengths', () => {
  const secret = new Uint8Array(32);
  expect(base64url(unbase64url(base64url(secret), 32))).toBe(base64url(secret));
  for (const invalid of ['AA==', 'AB', '', '%00', 'a'.repeat(129)]) expect(() => unbase64url(invalid, 1)).toThrow();
  expect(() => unbase64url(base64url(secret), 16)).toThrow();
});
