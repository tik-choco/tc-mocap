import { create } from '@bufbuild/protobuf';
import { expect, it } from 'vitest';
import { Pose2DFrameSchema, TimeSyncSchema } from '../gen/mocap/v1/mocap_pb';
import { decode, encode, envelope, MAX_ENVELOPE_BYTES } from './wire';

it('round trips signed and unsigned 64-bit values beyond 2^53', () => {
  const message = envelope({ case: 'timeSync', value: create(TimeSyncSchema, {
    roundId: 7, deviceClockId: 18_446_744_073_709_551_615n, hostSendNs: -9_007_199_254_740_993n,
    deviceReceiveNs: 9_007_199_254_740_995n, deviceSendNs: 9_007_199_254_740_997n,
  }) });
  expect(decode(encode(message))).toEqual(message);
});
it('bounds received frames before parsing and rejects wrong protocol versions', () => {
  expect(() => decode(new Uint8Array(MAX_ENVELOPE_BYTES + 1))).toThrow();
  expect(() => decode(new Uint8Array([8, 2]))).toThrow();
  expect(() => decode(new Uint8Array([8, 1]))).toThrow();
});
it('keeps one-person observations well below the frame limit', () => {
  const message = envelope({ case: 'pose2dFrame', value: create(Pose2DFrameSchema, {
    sessionId: 1n, sequence: 100n, cameraEpoch: 1, modelId: 'mediapipe-pose-landmarker-lite',
    modelRevision: 'float16-1', joints: Array.from({ length: 16 }, (_, i) => ({ joint: i + 5, u: 640, v: 360, score: 0.75 })),
    details: Array.from({ length: 51 }, (_, joint) => ({ joint, u: 640, v: 360, score: .75 })),
  }) });
  expect(encode(message).length).toBeLessThan(2048);
  expect(decode(encode(message))).toEqual(message);
});
