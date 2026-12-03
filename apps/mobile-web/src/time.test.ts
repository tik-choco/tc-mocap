import { expect, it } from 'vitest';
import { DEVICE_CLOCK_A, frameTime, millisecondsToNs } from './time';
import { TimestampKind } from './gen/mocap/v1/mocap_pb';

it('converts milliseconds including a clock older than 2^53 nanoseconds', () => {
  expect(millisecondsToNs(1.234567)).toBe(1234567n);
  expect(millisecondsToNs(9_007_199_255.25)).toBe(9007199255250000n);
  expect(millisecondsToNs(0)).toBe(0n);
  expect(DEVICE_CLOCK_A).toBe(10n);
  expect(() => millisecondsToNs(Infinity)).toThrow();
  expect(() => millisecondsToNs(-1)).toThrow();
});
it('uses camera captureTime when exposed, otherwise presentation, never mediaTime', () => {
  expect(frameTime({ captureTime: 20, mediaTime: 999 }, 30)).toMatchObject({ ns: 20_000_000n, kind: TimestampKind.SENSOR });
  expect(frameTime({ expectedDisplayTime: 22, presentationTime: 21, mediaTime: 999 }, 30)).toMatchObject({ ns: 22_000_000n, kind: TimestampKind.PRESENTATION_ESTIMATE });
  expect(frameTime({ presentationTime: 21 }, 30).ns).toBe(21_000_000n);
  expect(frameTime({ mediaTime: 999 }, 30)).toMatchObject({ ns: 30_000_000n, kind: TimestampKind.ARRIVAL });
});
