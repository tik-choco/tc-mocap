import { concat, deriveSignaling, deviceId, hmac, importPublicKey, sas, sha256, sign, text, unbase64url, verify } from './crypto';
import { makeResumeRecord, parseResumeRecord, validateNow, validatePeerId, type Invite, type ResumeRecord } from './invite';
import { MAX_FRAME, validateApplication, validateDelivery, type Delivery } from './records';

export { inviteToUrl, makeResumeRecord, parseInvite, parseResumeRecord, type Invite, type ResumeRecord } from './invite';
export { MAX_PLAINTEXT, type Delivery } from './records';

export type CloseReason = 'normal' | 'protocol' | 'authentication' | 'expired' | 'revoked' | 'rejected';
const reasons: CloseReason[] = ['normal', 'protocol', 'authentication', 'expired', 'revoked', 'rejected'];
export type Action =
  | { type: 'Send'; delivery: Delivery; bytes: Uint8Array }
  | { type: 'Deliver'; plaintext: Uint8Array }
  | { type: 'PairingPending'; deviceId: string; sas: string; label: string }
  | { type: 'Accepted'; deviceId: string; resume: ResumeRecord }
  | { type: 'SignalingSecretRotated'; resume: ResumeRecord }
  | { type: 'Closed'; reason: CloseReason };

function prefixed(value: Uint8Array): Uint8Array<ArrayBuffer> {
  const length = new Uint8Array(2);
  new DataView(length.buffer).setUint16(0, value.length, false);
  return concat(length, value);
}

/** Bind the room, both transport peers, device key and fresh nonces to the PC signature. */
export function transcriptInput(room: string, pcPeerId: string, devicePeerId: string, clientHello: Uint8Array, unsignedServerHello: Uint8Array): Uint8Array<ArrayBuffer> {
  if (!/^[A-Za-z0-9_-]{22}$/.test(room)) throw new Error('protocol');
  validatePeerId(pcPeerId); validatePeerId(devicePeerId);
  return concat(text('tc-mocap link v2'), prefixed(text(room)), prefixed(text(pcPeerId)), prefixed(text(devicePeerId)), clientHello, unsignedServerHello);
}

function checkLabel(label: string): void {
  if (text(label).length > 32 || /[\u0000-\u001f\u007f]/u.test(label) || new TextDecoder('utf-8', { fatal: true }).decode(text(label)) !== label) throw new Error('invalid_label');
}

/** Device authentication over a PSK-authenticated WebRTC data channel; no application encryption. */
export class DeviceLink {
  private state: 'new' | 'serverHello' | 'status' | 'pending' | 'accepted' | 'closed' = 'new';
  private queue: Promise<unknown> = Promise.resolve();
  private lastNow = 0;
  private deadline = 0;
  private clientHello?: Uint8Array;
  private th3?: Uint8Array;
  private rotated = false;
  private confirmation = '';
  private constructor(
    private readonly identity: CryptoKeyPair,
    private readonly publicKey: Uint8Array,
    private readonly route: Pick<Invite, 'room' | 'signalingSecret' | 'pcPeerId' | 'pcPublicKey'>,
    private readonly peerId: string,
    private readonly label: string,
    private readonly id: string,
    private token?: Uint8Array,
    private readonly inviteExpiry?: number,
  ) {}

  static async pair(identity: CryptoKeyPair, invite: Invite, devicePeerId: string, label = ''): Promise<DeviceLink> {
    const publicKey = await DeviceLink.validateIdentity(identity);
    validatePeerId(invite.pcPeerId); validatePeerId(devicePeerId); checkLabel(label);
    if (invite.token.length !== 32 || !Number.isSafeInteger(invite.expiresAt) || invite.expiresAt < 0 ||
        (await deriveSignaling(invite.signalingSecret)).room !== invite.room) throw new Error('invalid_invite');
    await importPublicKey(invite.pcPublicKey);
    return new DeviceLink(identity, publicKey, { room: invite.room, signalingSecret: concat(invite.signalingSecret), pcPeerId: invite.pcPeerId,
      pcPublicKey: concat(invite.pcPublicKey) }, devicePeerId, label, await deviceId(publicKey), concat(invite.token), invite.expiresAt);
  }

  static async resume(identity: CryptoKeyPair, record: ResumeRecord, devicePeerId: string, label = ''): Promise<DeviceLink> {
    const publicKey = await DeviceLink.validateIdentity(identity);
    await parseResumeRecord(record, publicKey);
    validatePeerId(devicePeerId); checkLabel(label);
    return new DeviceLink(identity, publicKey, { room: record.room, signalingSecret: unbase64url(record.signalingSecret, 32),
      pcPeerId: record.pcPeerId, pcPublicKey: unbase64url(record.pcPublicKey, 65) }, devicePeerId, label, record.deviceId);
  }

  private static async validateIdentity(identity: CryptoKeyPair): Promise<Uint8Array> {
    const algorithm = identity.privateKey.algorithm as EcKeyAlgorithm;
    if (identity.privateKey.extractable || identity.privateKey.type !== 'private' || algorithm.name !== 'ECDSA' || algorithm.namedCurve !== 'P-256') throw new Error('invalid_identity');
    const raw = new Uint8Array(await crypto.subtle.exportKey('raw', identity.publicKey));
    const message = text('tc-mocap identity check v2');
    if (!await verify(raw, message, await sign(identity.privateKey, message))) throw new Error('invalid_identity');
    return raw;
  }

  private serialized<T>(operation: () => Promise<T>): Promise<T> {
    const result = this.queue.then(operation);
    this.queue = result.catch(() => undefined);
    return result;
  }

  private time(now: number): void {
    validateNow(now);
    if (now < this.lastNow) throw new Error('expired');
    this.lastNow = now;
    if (this.state !== 'new' && this.state !== 'closed' && now >= this.deadline) throw new Error('expired');
  }

  private fail(reason: CloseReason): Action[] {
    if (this.state === 'closed') return [];
    this.state = 'closed';
    this.token?.fill(0); this.token = undefined;
    this.route.signalingSecret.fill(0);
    this.clientHello = undefined; this.th3 = undefined;
    return [{ type: 'Closed', reason }];
  }

  private failure(error: unknown): Action[] {
    return this.fail(error instanceof Error && error.message === 'expired' ? 'expired' :
      error instanceof Error && error.message === 'authentication' ? 'authentication' : 'protocol');
  }

  start(now: number): Promise<Action[]> {
    return this.serialized(async () => {
      if (this.state === 'closed') return [];
      try {
        this.time(now);
        if (this.state !== 'new') throw new Error('protocol');
        if (this.token && (this.inviteExpiry! <= now || this.inviteExpiry! - now > 120)) throw new Error('expired');
        const label = text(this.label);
        this.clientHello = concat(new Uint8Array([0, 1, 2, this.token ? 0 : 1]), this.publicKey,
          crypto.getRandomValues(new Uint8Array(32)), new Uint8Array([label.length]), label);
        this.state = 'serverHello'; this.deadline = now + 10;
        return [{ type: 'Send', delivery: 'reliable', bytes: concat(this.clientHello) }];
      } catch (error) { return this.failure(error); }
    });
  }

  /** mistlib omits delivery metadata; all PC controls use its reliable channel. */
  handle(bytes: Uint8Array, now: number): Promise<Action[]> { return this.handleOn('reliable', bytes, now); }

  handleOn(delivery: Delivery, bytes: Uint8Array, now: number): Promise<Action[]> {
    if (bytes.length > MAX_FRAME) return this.serialized(async () => {
      if (this.state === 'closed') return [];
      try { this.time(now); return this.fail('protocol'); } catch (error) { return this.failure(error); }
    });
    const owned = concat(bytes);
    return this.serialized(async () => {
      if (this.state === 'closed') return [];
      try {
        this.time(now); validateDelivery(delivery);
        if (this.state === 'serverHello') return await this.serverHello(delivery, owned);
        if (!this.th3 || !['status', 'pending', 'accepted'].includes(this.state)) throw new Error('protocol');
        if (owned[0] !== 0) {
          validateApplication(owned);
          if (this.state !== 'accepted' || this.rotated) throw new Error('protocol');
          return [{ type: 'Deliver', plaintext: owned }];
        }
        if (delivery !== 'reliable' || owned[2] !== 2) throw new Error('protocol');
        const kind = owned[1];
        if (kind === 0x23) {
          if (this.state !== 'accepted' || this.rotated || owned.length !== 99) throw new Error('protocol');
          const secret = owned.slice(3, 35);
          const digest = await sha256(text('tc-mocap rotate v2'), this.th3, secret);
          if (!await verify(this.route.pcPublicKey, digest, owned.slice(35))) throw new Error('authentication');
          const route = { ...this.route, signalingSecret: secret, room: (await deriveSignaling(secret)).room };
          const resume = await makeResumeRecord(route, this.publicKey);
          this.rotated = true;
          return [{ type: 'SignalingSecretRotated', resume }];
        }
        if ((kind !== 0x20 && kind !== 0x22) || owned.length !== 68) throw new Error('protocol');
        const value = owned[3];
        const digest = await sha256(text(kind === 0x20 ? 'tc-mocap status v2' : 'tc-mocap close v2'), this.th3, new Uint8Array([value]));
        if (!await verify(this.route.pcPublicKey, digest, owned.slice(4))) throw new Error('authentication');
        if (kind === 0x22) {
          if (value >= reasons.length) throw new Error('protocol');
          return this.fail(reasons[value]);
        }
        if (value > 2 || this.state === 'accepted') throw new Error('protocol');
        if (value === 2) return this.fail('rejected');
        if (value === 1) {
          if (!this.inviteExpiry || this.state !== 'status') throw new Error('protocol');
          this.state = 'pending'; this.deadline = now + 120;
          return [{ type: 'PairingPending', deviceId: this.id, sas: this.confirmation, label: this.label }];
        }
        if (this.inviteExpiry && this.state !== 'pending') throw new Error('protocol');
        this.state = 'accepted'; this.deadline = now + 3600;
        return [{ type: 'Accepted', deviceId: this.id, resume: await makeResumeRecord(this.route, this.publicKey) }];
      } catch (error) { return this.failure(error); }
    });
  }

  private async serverHello(delivery: Delivery, bytes: Uint8Array): Promise<Action[]> {
    if (delivery !== 'reliable' || bytes.length !== 164 || bytes[0] !== 0 || bytes[1] !== 2 || bytes[2] !== 2) throw new Error('protocol');
    if (!bytes.slice(3, 68).every((value, index) => value === this.route.pcPublicKey[index])) throw new Error('authentication');
    const unsigned = bytes.slice(0, 100);
    const signature = bytes.slice(100);
    const th2 = await sha256(transcriptInput(this.route.room, this.route.pcPeerId, this.peerId, this.clientHello!, unsigned));
    if (!await verify(this.route.pcPublicKey, th2, signature)) throw new Error('authentication');
    const th3 = await sha256(th2, signature);
    const mac = this.token ? await hmac(this.token, th3) : new Uint8Array();
    this.token?.fill(0); this.token = undefined;
    this.confirmation = await sas(th3);
    const finish = concat(new Uint8Array([0, 3, 2]), await sign(this.identity.privateKey, th3), mac);
    this.th3 = th3; this.clientHello = undefined; this.state = 'status';
    return [{ type: 'Send', delivery: 'reliable', bytes: finish }];
  }

  /** Preserve the exact protobuf bytes after approval; DTLS supplies record protection. */
  seal(delivery: Delivery, plaintext: Uint8Array, now: number): Promise<Uint8Array> {
    const oversized = plaintext.length > MAX_FRAME;
    const owned = oversized ? undefined : concat(plaintext);
    return this.serialized(async () => {
      try { this.time(now); } catch (error) { this.failure(error); throw new Error('expired'); }
      if (this.state !== 'accepted' || this.rotated) throw new Error('not_ready');
      if (oversized) throw new Error('too_large');
      validateDelivery(delivery); validateApplication(owned!);
      return owned!;
    });
  }

  tick(now: number): Promise<Action[]> {
    return this.serialized(async () => {
      if (this.state === 'closed') return [];
      try { this.time(now); return []; } catch (error) { return this.failure(error); }
    });
  }

  close(now: number): Promise<Action[]> {
    return this.serialized(async () => {
      if (this.state === 'closed') return [];
      try {
        this.time(now);
        const actions: Action[] = [];
        if (this.th3 && this.state !== 'status') {
          const digest = await sha256(text('tc-mocap close v2'), this.th3, new Uint8Array([0]));
          actions.push({ type: 'Send', delivery: 'reliable', bytes: concat(new Uint8Array([0, 0x22, 2, 0]), await sign(this.identity.privateKey, digest)) });
        }
        return [...actions, ...this.fail('normal')];
      } catch (error) { return this.failure(error); }
    });
  }
}

