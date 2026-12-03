const utf8 = new TextEncoder();

/** Copy and concatenate bytes into a WebCrypto-compatible buffer. */
export function concat(...parts: Uint8Array[]): Uint8Array<ArrayBuffer> {
  const bytes = new Uint8Array(parts.reduce((length, part) => length + part.length, 0));
  let offset = 0;
  for (const part of parts) { bytes.set(part, offset); offset += part.length; }
  return bytes;
}

export function text(value: string): Uint8Array<ArrayBuffer> { return utf8.encode(value); }

export function base64url(bytes: Uint8Array): string {
  return btoa(String.fromCharCode(...bytes)).replace(/\+/g, '-').replace(/\//g, '_').replace(/=+$/, '');
}

/** Reject alternate encodings as well as incorrect lengths. */
export function unbase64url(value: unknown, length: number): Uint8Array<ArrayBuffer> {
  if (typeof value !== 'string' || value.length > 128 || !/^[A-Za-z0-9_-]+$/.test(value)) throw new Error('invalid_encoding');
  const bytes = Uint8Array.from(atob(value.replace(/-/g, '+').replace(/_/g, '/')), character => character.charCodeAt(0));
  if (bytes.length !== length || base64url(bytes) !== value) throw new Error('invalid_encoding');
  return bytes;
}

export async function sha256(...parts: Uint8Array[]): Promise<Uint8Array<ArrayBuffer>> {
  return new Uint8Array(await crypto.subtle.digest('SHA-256', concat(...parts)));
}

export async function hmac(secret: Uint8Array, message: Uint8Array): Promise<Uint8Array<ArrayBuffer>> {
  const key = await crypto.subtle.importKey('raw', concat(secret), { name: 'HMAC', hash: 'SHA-256' }, false, ['sign']);
  return new Uint8Array(await crypto.subtle.sign('HMAC', key, concat(message)));
}

/** Domain-separated PC signaling secret derivation with an empty HKDF salt. */
export async function deriveSignaling(secret: Uint8Array): Promise<{ room: string; psk: string }> {
  if (secret.length !== 32) throw new Error('invalid_secret');
  const input = await crypto.subtle.importKey('raw', concat(secret), 'HKDF', false, ['deriveBits']);
  const derive = async (info: string) => new Uint8Array(await crypto.subtle.deriveBits(
    { name: 'HKDF', hash: 'SHA-256', salt: new Uint8Array(), info: text(info) }, input, 256));
  const [room, psk] = await Promise.all([derive('tc-mocap room v2'), derive('tc-mocap mistlib psk v2')]);
  return { room: base64url(room).slice(0, 22), psk: base64url(psk) };
}

export async function sign(key: CryptoKey, message: Uint8Array): Promise<Uint8Array<ArrayBuffer>> {
  const signature = new Uint8Array(await crypto.subtle.sign({ name: 'ECDSA', hash: 'SHA-256' }, key, concat(message)));
  if (signature.length !== 64) throw new Error('invalid_signature');
  return signature;
}

/** Import validates that the SEC1 point belongs to P-256. */
export function importPublicKey(raw: Uint8Array): Promise<CryptoKey> {
  if (raw.length !== 65 || raw[0] !== 4) throw new Error('invalid_key');
  return crypto.subtle.importKey('raw', concat(raw), { name: 'ECDSA', namedCurve: 'P-256' }, false, ['verify']);
}

export async function verify(raw: Uint8Array, message: Uint8Array, signature: Uint8Array): Promise<boolean> {
  if (signature.length !== 64) return false;
  const key = await importPublicKey(raw);
  return crypto.subtle.verify({ name: 'ECDSA', hash: 'SHA-256' }, key, concat(signature), concat(message));
}

export async function deviceId(raw: Uint8Array): Promise<string> {
  return new DataView((await sha256(raw)).buffer).getBigUint64(0, false).toString();
}

export async function sas(th3: Uint8Array): Promise<string> {
  return (new DataView((await sha256(text('sas'), th3)).buffer).getUint32(0, false) % 1_000_000).toString().padStart(6, '0');
}
