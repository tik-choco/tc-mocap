import { copy } from '../ui/copy';
import { base64url, deriveSignaling, deviceId, importPublicKey, unbase64url } from './crypto';

export interface Invite {
  room: string;
  signalingSecret: Uint8Array;
  pcPeerId: string;
  pcPublicKey: Uint8Array;
  token: Uint8Array;
  expiresAt: number;
}

/** Persist the pin and signaling secret, never the one-time invite token. */
export interface ResumeRecord {
  version: 2;
  signalingSecret: string;
  room: string;
  pcPeerId: string;
  pcPublicKey: string;
  deviceId: string;
}

export function validatePeerId(value: unknown): string {
  if (typeof value !== 'string' || !/^[A-Za-z0-9_-]{1,128}$/.test(value)) throw new Error('invalid_peer');
  return value;
}

export function validateNow(now: number): void {
  if (!Number.isSafeInteger(now) || now < 0 || now > Number.MAX_SAFE_INTEGER - 3600) throw new Error('invalid_time');
}

function baseUrl(value: string): string {
  if (value.length > 2048 || !/^https:\/\//.test(value) || /[\u0000-\u0020\u007f-\uffff?#@\\]/u.test(value)) throw new Error('invalid_url');
  const authority = value.slice(8).split('/')[0];
  if (!/^[A-Za-z0-9.:-]+$/.test(authority)) throw new Error('invalid_url');
  const parts = authority.split(':');
  if (parts.length > 2 || parts[0].split('.').some(label => !/^[A-Za-z0-9](?:[A-Za-z0-9-]*[A-Za-z0-9])?$/.test(label))) throw new Error('invalid_url');
  if (parts.length === 2 && (!/^[0-9]+$/.test(parts[1]) || Number(parts[1]) < 1 || Number(parts[1]) > 65_535)) throw new Error('invalid_url');
  return value;
}

function validateInvite(invite: Invite, now: number): void {
  validateNow(now);
  validatePeerId(invite.pcPeerId);
  if (!/^[A-Za-z0-9_-]{22}$/.test(invite.room) || invite.signalingSecret.length !== 32 || invite.token.length !== 32 || invite.pcPublicKey.length !== 65 || invite.pcPublicKey[0] !== 4) throw new Error('invalid_invite');
  if (!Number.isSafeInteger(invite.expiresAt) || invite.expiresAt <= now || invite.expiresAt - now > 120) throw new Error('expired');
}

/** The six values are fragment-only and have canonical ASCII encodings. */
export async function inviteToUrl(invite: Invite, pwaUrl: string, now: number): Promise<string> {
  validateInvite(invite, now);
  await importPublicKey(invite.pcPublicKey);
  if ((await deriveSignaling(invite.signalingSecret)).room !== invite.room) throw new Error('invalid_invite');
  return `${baseUrl(pwaUrl)}#v=2&s=${base64url(invite.signalingSecret)}&p=${invite.pcPeerId}&k=${base64url(invite.pcPublicKey)}&t=${base64url(invite.token)}&e=${invite.expiresAt}`;
}

/** Validate routing values and the actual pinned curve point before connecting. */
export async function parseInvite(value: string, now: number): Promise<Invite> {
  if (value.length > 2600) throw new Error('invalid_invite');
  const separator = value.indexOf('#');
  if (separator < 0) throw new Error('invalid_invite');
  baseUrl(value.slice(0, separator));
  const fragment = value.slice(separator + 1);
  if (!/^[A-Za-z0-9_=&-]+$/.test(fragment)) throw new Error('invalid_invite');
  const entries = fragment.split('&').map(entry => entry.split('='));
  if (entries.length !== 6 || entries.some((entry, index) => entry.length !== 2 || entry[0] !== ['v', 's', 'p', 'k', 't', 'e'][index])) throw new Error('invalid_invite');
  const values = entries.map(entry => entry[1]);
  if (values[0] !== '2' || !/^[1-9][0-9]{0,15}$/.test(values[5])) throw new Error('invalid_invite');
  const invite: Invite = {
    room: (await deriveSignaling(unbase64url(values[1], 32))).room, signalingSecret: unbase64url(values[1], 32), pcPeerId: validatePeerId(values[2]),
    pcPublicKey: unbase64url(values[3], 65), token: unbase64url(values[4], 32), expiresAt: Number(values[5]),
  };
  validateInvite(invite, now);
  await importPublicKey(invite.pcPublicKey);
  return invite;
}

export async function makeResumeRecord(invite: Pick<Invite, 'room' | 'signalingSecret' | 'pcPeerId' | 'pcPublicKey'>, devicePublicKey: Uint8Array): Promise<ResumeRecord> {
  const record: ResumeRecord = { version: 2, room: invite.room, signalingSecret: base64url(invite.signalingSecret), pcPeerId: invite.pcPeerId, pcPublicKey: base64url(invite.pcPublicKey), deviceId: await deviceId(devicePublicKey) };
  await parseResumeRecord(record, devicePublicKey);
  return record;
}

/** Bind a stored pin to the device signing identity used for this connection. */
export async function parseResumeRecord(value: unknown, devicePublicKey: Uint8Array): Promise<ResumeRecord> {
  if (!value || typeof value !== 'object' || Array.isArray(value)) throw new Error('invalid_resume');
  const record = value as Record<string, unknown>;
  if (record.version === 1) throw new Error(copy.pairAgain.ja);
  if (Object.keys(record).sort().join(',') !== 'deviceId,pcPeerId,pcPublicKey,room,signalingSecret,version' || record.version !== 2) throw new Error('invalid_resume');
  if ((await deriveSignaling(unbase64url(record.signalingSecret, 32))).room !== record.room) throw new Error('invalid_resume');
  validatePeerId(record.pcPeerId);
  await importPublicKey(unbase64url(record.pcPublicKey, 65));
  if (typeof record.deviceId !== 'string' || !/^(0|[1-9][0-9]{0,19})$/.test(record.deviceId) || BigInt(record.deviceId) > 0xffffffffffffffffn || record.deviceId !== await deviceId(devicePublicKey)) throw new Error('invalid_resume');
  return { version: 2, signalingSecret: record.signalingSecret as string, room: record.room as string, pcPeerId: record.pcPeerId as string, pcPublicKey: record.pcPublicKey as string, deviceId: record.deviceId };
}
