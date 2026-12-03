import { TimestampKind } from './gen/mocap/v1/mocap_pb';

export const DEVICE_CLOCK_A = 0xan;

/** Convert monotonic milliseconds to integer ns without a large floating product. */
export function millisecondsToNs(ms: number): bigint {
  if (!Number.isFinite(ms) || ms < 0 || !Number.isSafeInteger(Math.trunc(ms))) throw new Error('時計が不正です。');
  const whole = Math.trunc(ms);
  return BigInt(whole) * 1_000_000n + BigInt(Math.round((ms - whole) * 1_000_000));
}

/** Device timeline A is always the window performance clock. */
export function nowNs(): bigint { return millisecondsToNs(performance.now()); }

/** Optional RVFC camera capture timestamp; mediaTime is never an exposure time. */
export interface FrameMetadata {
  captureTime?: number;
  expectedDisplayTime?: number;
  presentationTime?: number;
  mediaTime?: number;
}

/** Local captureTime means camera capture per RVFC spec, not measured exposure. */
export function frameTime(metadata: FrameMetadata | undefined, now: number): { ns: bigint; kind: TimestampKind; uncertaintyUs: number } {
  if (metadata?.captureTime !== undefined && Number.isFinite(metadata.captureTime) && metadata.captureTime >= 0) {
    return { ns: millisecondsToNs(metadata.captureTime), kind: TimestampKind.SENSOR, uncertaintyUs: 10_000 };
  }
  const presentation = metadata?.expectedDisplayTime ?? metadata?.presentationTime;
  if (presentation !== undefined && Number.isFinite(presentation) && presentation >= 0) {
    return { ns: millisecondsToNs(presentation), kind: TimestampKind.PRESENTATION_ESTIMATE, uncertaintyUs: 50_000 };
  }
  return { ns: millisecondsToNs(now), kind: TimestampKind.ARRIVAL, uncertaintyUs: 100_000 };
}
