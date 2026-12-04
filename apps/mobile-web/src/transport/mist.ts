import { copy } from '../ui/copy';
import init, { Delivery as MistDelivery, MistEvent, get_config, init_with_config, join_room,
  leave_room_async, register_event_callback, send_message_in_room } from '@tik-choco/mistlib';
import wasmUrl from '@tik-choco/mistlib/mistlib_wasm_bg.wasm?url';
import type { Delivery } from '../link';
import { concat, deriveSignaling } from '../link/crypto';

export const MIST_CONFIG = {
  signalingUrl: '',
  iceServers: [], maxMessageBytes: 65536, hopCount: 0, storageMaxCapacityMb: 0,
  storageSpatialDecayEnabled: false, maxConnectionCount: 8, aoiRange: 100,
  signaling: { mode: 'nostr_auto', nostr: { relays: [], discoveryKind: 25049, messageKind: 25050,
    ttlSeconds: 600, inviteSalt: 'tc-mocap-v2', inviteCode: '' } },
};

export function makeMistConfig(psk: string): typeof MIST_CONFIG {
  if (!/^[A-Za-z0-9_-]{43}$/.test(psk)) throw new Error('設定検証失敗');
  return { ...MIST_CONFIG, signaling: { ...MIST_CONFIG.signaling,
    nostr: { ...MIST_CONFIG.signaling.nostr, inviteCode: psk } } };
}

/** Verify both the exact secret-derived PSK and the privacy constraints after init. */
function verifyExpectedConfig(json: string, expectedPsk: string): void {
  const config = JSON.parse(json);
  if (!/^[A-Za-z0-9_-]{43}$/.test(expectedPsk) ||
      !Array.isArray(config.iceServers) || config.iceServers.length !== 0 ||
      config.signaling?.mode !== MIST_CONFIG.signaling.mode ||
      config.hopCount !== 0 || config.storageMaxCapacityMb !== 0 || config.storageSpatialDecayEnabled !== false ||
      config.maxMessageBytes !== 65536 || config.signaling.nostr?.inviteSalt !== 'tc-mocap-v2' ||
      config.signaling.nostr?.inviteCode !== expectedPsk) throw new Error('設定検証失敗');
}
export const verifyConfig = verifyExpectedConfig;

/** A single pinned destination; room membership never authorizes application data. */
export class MistTransport {
  private stopped = true;
  private connected = false;
  private generation = 0;
  private timer?: ReturnType<typeof setTimeout>;
  private attempts = 0;
  private latest?: Uint8Array;
  private flush?: ReturnType<typeof setTimeout>;
  private teardown: Promise<unknown> = Promise.resolve();
  private joined = false;
  private teardownFailed = false;
  private secret?: Uint8Array;
  readonly peerId = crypto.randomUUID();

  constructor(public room: string, readonly pcPeerId: string,
    private status: (text: string) => void, private onConnected: () => void,
    private receive: (bytes: Uint8Array, receivedAt: bigint) => void, private disconnected: () => void,
    signalingSecret?: Uint8Array) {
    if (!/^[A-Za-z0-9_-]{1,128}$/.test(pcPeerId) || !/^[A-Za-z0-9_-]{22}$/.test(room)) throw new Error('経路が不正です');
    if (signalingSecret) {
      if (signalingSecret.length !== 32) throw new Error('経路が不正です');
      this.secret = concat(signalingSecret);
    }
  }

  async start(): Promise<void> {
    this.stopped = false;
    const generation = ++this.generation;
    this.status(copy.signaling.ja);
    try {
      if (!this.secret) throw new Error(copy.pairAgain.ja);
      const { room, psk } = await deriveSignaling(this.secret);
      if (room !== this.room) throw new Error('経路が不正です');
      await this.teardown;
      await init({ module_or_path: wasmUrl });
      if (this.stopped || generation !== this.generation) return;
      if (!init_with_config(this.peerId, JSON.stringify(makeMistConfig(psk)))) throw new Error('設定を適用できません');
      const verifyConfig = (json: string) => verifyExpectedConfig(json, psk);
      verifyConfig(get_config());
      register_event_callback((type: number, from: string, payload: unknown, room: string) => {
        if (this.stopped || generation !== this.generation || room !== this.room) return;
        if (type === MistEvent.RoomJoined) { this.status(copy.lookingForPc.ja); return; }
        if (type === MistEvent.RoomJoinFailed || type === MistEvent.RoomLeft) { this.retry(); return; }
        if (from !== this.pcPeerId) return;
        if (type === MistEvent.PeerConnected && !this.connected) {
          this.connected = true; this.attempts = 0; clearTimeout(this.timer); this.onConnected();
        } else if (type === MistEvent.PeerDisconnected) this.retry();
        else if (type === MistEvent.Raw && this.connected && payload instanceof Uint8Array && payload.length <= 65536) {
          this.receive(payload.slice(), BigInt(Math.round(performance.now() * 1e6)));
        }
      });
      join_room(this.room);
      this.joined = true;
      this.timer = setTimeout(() => this.retry(), 30_000);
    } catch {
      if (generation !== this.generation || this.stopped) return;
      if (this.teardownFailed) {
        this.stop(); this.disconnected(); this.status(copy.unsafeSwitch.ja);
      } else this.retry();
    }
  }

  private leave(): void {
    // The pinned async API removes the room synchronously and waits for the old
    // signaler/data channels to close before a new room session may be built.
    if (!this.joined) return;
    this.joined = false;
    try {
      this.teardown = leave_room_async(this.room).catch(error => { this.teardownFailed = true; throw error; });
    } catch (error) {
      this.teardownFailed = true; this.teardown = Promise.reject(error);
    }
    // Observe rejection without replacing the barrier; start must still fail closed.
    void this.teardown.catch(() => {});
  }

  private retry(): void {
    if (this.stopped) return;
    this.connected = false; this.latest = undefined;
    clearTimeout(this.timer); clearTimeout(this.flush); this.flush = undefined;
    ++this.generation;
    this.leave(); this.disconnected();
    this.status(copy.pcRetry.ja);
    this.timer = setTimeout(() => { void this.start(); }, Math.min(30_000, 500 * 2 ** Math.min(this.attempts++, 6)));
  }

  /** Leave and rebuild the signaling session; changing active config does not re-key it. */
  reconnect(): void { this.retry(); }

  /** Call only after the authenticated rotation record is durably saved. */
  rotate(room: string, signalingSecret: Uint8Array): void {
    if (this.stopped || !/^[A-Za-z0-9_-]{22}$/.test(room) || signalingSecret.length !== 32) throw new Error('経路が不正です');
    this.retry();
    this.room = room;
    this.secret?.fill(0); this.secret = concat(signalingSecret);
  }

  /** Observation queue depth is one; controls preserve ordered delivery. */
  send(delivery: Delivery, bytes: Uint8Array): boolean {
    if (this.stopped || !this.connected || bytes.length === 0 || bytes.length > 65536) return false;
    if (delivery === 'unreliable') {
      this.latest = bytes.slice();
      this.flush ??= setTimeout(() => {
        this.flush = undefined;
        const latest = this.latest; this.latest = undefined;
        if (latest && this.connected && !this.stopped) this.transmit('unreliable', latest);
      }, 0);
    } else this.transmit(delivery, bytes);
    return true;
  }

  private transmit(delivery: Delivery, bytes: Uint8Array): void {
    try { send_message_in_room(this.room, this.pcPeerId, bytes, delivery === 'reliable' ? MistDelivery.Reliable : MistDelivery.Unreliable); }
    catch { this.retry(); }
  }

  stop(): void {
    this.stopped = true; this.connected = false; ++this.generation; this.latest = undefined;
    clearTimeout(this.timer); clearTimeout(this.flush); this.flush = undefined;
    this.leave();
    this.secret?.fill(0); this.secret = undefined;
  }
}
