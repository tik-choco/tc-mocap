import { copy } from '../ui/copy';
import { create } from '@bufbuild/protobuf';
import { CapabilitiesSchema, HelloSchema, ProcessingMode, TimeSyncSchema, type Envelope,
  type CalibrationControl, type CalibrationFeedback } from '../gen/mocap/v1/mocap_pb';
import { DeviceLink, type Action, type Invite } from '../link';
import { unbase64url } from '../link/crypto';
import { identityStore, type DeviceIdentity } from '../pairing/store';
import { MistTransport } from '../transport/mist';
import { DEVICE_CLOCK_A, nowNs } from '../time';
import { HAND_MODEL_ID } from '../inference/hands';
import { MODEL_ID } from '../inference/model';
import { decode, encode, envelope } from './wire';

/** Protobuf over a PSK-authenticated DTLS channel; no LAN socket or HTTP. */
const closeMessages = {
  normal: copy.linkClosed.ja,
  protocol: copy.linkProtocol.ja,
  authentication: copy.linkAuthentication.ja,
  expired: copy.linkExpired.ja,
  revoked: copy.linkRevoked.ja,
  rejected: copy.linkRejected.ja,
};

export class DeviceClient {
  private transport: MistTransport;
  private link?: DeviceLink;
  private stopped = true;
  private accepted = false;
  private generation = 0;
  private tick?: ReturnType<typeof setInterval>;
  private operations: Promise<unknown> = Promise.resolve();
  private latest?: Uint8Array;
  private sending = false;
  private controls = 0;
  private queued = 0;
  sessionId = 0n;
  captureTimeAvailable = false;
  private handsEnabled = false;

  constructor(private identity: DeviceIdentity, private status: (state: string, ready: boolean) => void,
    private onReady: () => void, private onGoodbye: () => void, private invite?: Invite,
    private pairing: (sas: string) => void = () => {},
    private calibration: (control: CalibrationControl) => void = () => {},
    private feedback: (feedback: CalibrationFeedback) => void = () => {}) {
    const route = invite ?? identity.resume;
    if (!route) throw new Error(copy.unpaired.ja);
    this.transport = new MistTransport(route.room, route.pcPeerId,
      text => this.status(text, false), () => this.enqueue(() => this.handshake()),
      (bytes, t2) => this.enqueue(async () => {
        if (!this.link) throw new Error('not_ready');
        const generation = this.generation;
        // mistlib omits delivery metadata; PC controls use its reliable channel.
        const actions = await this.link.handle(bytes, this.now());
        if (generation === this.generation) await this.actions(actions, t2);
      }), () => { ++this.generation; this.accepted = false; this.link = undefined; this.latest = undefined; this.sending = false; this.onGoodbye(); }, invite ? invite.signalingSecret : unbase64url(identity.resume!.signalingSecret, 32));
  }

  private now(): number { return Math.floor(Date.now() / 1000); }
  get ready(): boolean { return !this.stopped && this.accepted; }
  private enqueue(work: () => Promise<void>, finished: () => void = () => {}): void {
    if (this.queued >= 64) { finished(); this.fail(copy.queueLimit.ja); return; }
    ++this.queued;
    const generation = this.generation;
    this.operations = this.operations.then(async () => { if (!this.stopped && generation === this.generation) await work(); })
      .catch(error => {
        if (generation !== this.generation) return;
        if (error instanceof Error && error.message === 'expired' && this.accepted && this.identity.resume) this.transport.reconnect();
        else this.fail(copy.authError.ja);
      })
      .finally(() => { --this.queued; finished(); });
  }

  connect(): void {
    if (!this.stopped) return;
    this.stopped = false;
    void this.transport.start();
    this.tick = setInterval(() => this.enqueue(async () => {
      const generation = this.generation;
      if (this.link) {
        const actions = await this.link.tick(this.now());
        if (generation === this.generation) await this.actions(actions);
      }
    }), 1000);
  }

  private async handshake(): Promise<void> {
    const generation = this.generation;
    const link = this.invite ? await DeviceLink.pair(this.identity.keys, this.invite, this.transport.peerId) :
      await DeviceLink.resume(this.identity.keys, this.identity.resume!, this.transport.peerId);
    if (this.stopped || generation !== this.generation) return;
    this.link = link;
    await this.actions(await link.start(this.now()));
  }

  private async actions(actions: Action[], receivedAt = nowNs()): Promise<void> {
    const generation = this.generation;
    for (const action of actions) {
      if (this.stopped || generation !== this.generation) return;
      if (action.type === 'Send') { if (!this.transport.send(action.delivery, action.bytes)) throw new Error('transport'); }
      else if (action.type === 'PairingPending') { this.status(copy.pairing.ja, false); this.pairing(action.sas); }
      else if (action.type === 'Accepted') {
        this.identity = { keys: this.identity.keys, resume: action.resume };
        await identityStore('write', this.identity);
        if (this.stopped || generation !== this.generation) return;
        this.invite?.token.fill(0); this.invite?.signalingSecret.fill(0); this.invite = undefined;
        const random = crypto.getRandomValues(new Uint32Array(2));
        this.sessionId = (BigInt(random[0]) << 32n | BigInt(random[1])) || 1n;
        this.accepted = true;
        this.send(envelope({ case: 'hello', value: create(HelloSchema, {
          minProtocolVersion: 1, maxProtocolVersion: 1, deviceId: BigInt(action.deviceId),
          sessionId: this.sessionId, mode: ProcessingMode.KEYPOINTS_ONLY, appVersion: '0.1.0',
        }) }));
        this.sendCapabilities(); this.status(copy.encrypted.ja, true); this.onReady();
      } else if (action.type === 'SignalingSecretRotated') {
        this.accepted = false; this.latest = undefined; this.sending = false;
        this.onGoodbye();
        const identity = { keys: this.identity.keys, resume: action.resume };
        try { await identityStore('write', identity); }
        catch {
          // A disconnect may have changed generation while storage was pending.
          // Stop explicitly so its retry cannot resume using the old secret.
          if (!this.stopped) this.fail(copy.saveConnectionFailed.ja);
          return;
        }
        this.identity = identity;
        if (this.stopped) return;
        // Persistence is the barrier: never leave for the new PSK before saving it.
        this.transport.rotate(action.resume.room, unbase64url(action.resume.signalingSecret, 32));
        return;
      } else if (action.type === 'Deliver') this.receive(decode(action.plaintext), receivedAt);
      else if (action.reason === 'expired' && this.accepted && this.identity.resume) this.transport.reconnect();
      else this.fail(closeMessages[action.reason]);
    }
  }

  private receive(message: Envelope, t2: bigint): void {
    if (message.body.case === 'timeSync') this.send(envelope({ case: 'timeSync', value: create(TimeSyncSchema, {
      roundId: message.body.value.roundId, hostSendNs: message.body.value.hostSendNs,
      deviceClockId: DEVICE_CLOCK_A, deviceReceiveNs: t2, deviceSendNs: nowNs(),
    }) }));
    else if (message.body.case === 'calibrationControl') this.calibration(message.body.value);
    else if (message.body.case === 'calibrationFeedback') this.feedback(message.body.value);
    else if (message.body.case === 'goodbye') { this.close(); this.status(copy.stoppedByPc.ja, false); }
    else throw new Error('Unexpected PC message');
  }

  sendCapabilities(): void {
    this.send(envelope({ case: 'capabilities', value: create(CapabilitiesSchema, {
      modelIds: this.handsEnabled ? [MODEL_ID, HAND_MODEL_ID] : [MODEL_ID], webgpu: 'gpu' in navigator,
      offscreenCanvas: typeof OffscreenCanvas !== 'undefined',
      requestVideoFrameCallback: 'requestVideoFrameCallback' in HTMLVideoElement.prototype,
      captureTimeAvailable: this.captureTimeAvailable, maxCameras: 1,
    }) }));
  }

  /** Advertise the optional hand model after the user changes the control. */
  setHandsEnabled(enabled: boolean): void {
    if (this.handsEnabled === enabled) return;
    this.handsEnabled = enabled;
    this.sendCapabilities();
  }

  /** Bound work before sending, retaining only the newest pose observation. */
  send(message: Envelope): boolean {
    if (!this.ready || !this.link) return false;
    const bytes = encode(message);
    if (message.body.case === 'pose2dFrame') {
      this.latest = bytes;
      if (!this.sending) { this.sending = true; this.enqueue(() => this.drain()); }
    } else {
      if (this.controls >= 32) { this.fail(copy.controlQueueLimit.ja); return false; }
      ++this.controls;
      const link = this.link;
      const generation = this.generation;
      this.enqueue(async () => {
        const sealed = await link.seal('reliable', bytes, this.now());
        if (this.ready && generation === this.generation && !this.transport.send('reliable', sealed)) throw new Error('transport');
      }, () => { --this.controls; });
    }
    return true;
  }

  private async drain(): Promise<void> {
    const generation = this.generation;
    try {
      const bytes = this.latest; this.latest = undefined;
      if (bytes && this.ready && this.link) {
        const sealed = await this.link.seal('unreliable', bytes, this.now());
        if (this.ready && generation === this.generation) this.transport.send('unreliable', sealed);
      }
    } finally {
      this.sending = false;
      if (this.latest && this.ready) { this.sending = true; this.enqueue(() => this.drain()); }
    }
  }
  private fail(reason: string): void { this.close(); this.status(`${copy.failurePrefix.ja}${reason}`, false); }

  close(): void {
    this.stopped = true; ++this.generation; this.accepted = false; this.latest = undefined; this.sending = false;
    clearInterval(this.tick); this.transport.stop(); this.link = undefined;
    this.invite?.token.fill(0); this.invite?.signalingSecret.fill(0); this.invite = undefined; this.onGoodbye();
  }

  /** Wait for an in-flight identity save before deleting all device storage. */
  async settled(): Promise<void> { await this.operations; }
}
