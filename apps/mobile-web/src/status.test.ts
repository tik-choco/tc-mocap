import { expect, it } from 'vitest';
import { ProcessingMode } from './gen/mocap/v1/mocap_pb';
import { privacyBanner } from './status';

it('distinguishes stopped, local pose processing, board calibration and explicit video', () => {
  expect(privacyBanner(true)).toBe('映像はこの端末内だけ（関節のみ送信）');
  expect(privacyBanner(false)).toBe('撮影停止中');
  expect(privacyBanner(true, ProcessingMode.LAN_VIDEO)).toBe('映像を承認済みPCへLAN送信中');
  expect(privacyBanner(true, ProcessingMode.KEYPOINTS_ONLY, true)).toBe('校正中（ボードの角点のみ送信）');
  expect(privacyBanner(false, ProcessingMode.KEYPOINTS_ONLY, true)).toBe('撮影停止中');
});
