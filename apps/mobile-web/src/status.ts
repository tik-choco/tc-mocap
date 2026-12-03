import { ProcessingMode } from './gen/mocap/v1/mocap_pb';

/** Persistent device-side privacy status, including board calibration. */
export function privacyBanner(active: boolean, mode = ProcessingMode.KEYPOINTS_ONLY, calibrating = false): string {
  if (!active) return '撮影停止中';
  if (calibrating) return '校正中（ボードの角点のみ送信）';
  return mode === ProcessingMode.LAN_VIDEO ? '映像を承認済みPCへLAN送信中' : '映像はこの端末内だけ（関節のみ送信）';
}
