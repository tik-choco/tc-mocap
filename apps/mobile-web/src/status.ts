import { copy } from './ui/copy';
import { ProcessingMode } from './gen/mocap/v1/mocap_pb';

/** Persistent device-side privacy status, including board calibration. */
export function privacyBanner(active: boolean, mode = ProcessingMode.KEYPOINTS_ONLY, calibrating = false): string {
  if (!active) return copy.stopped.ja;
  if (calibrating) return copy.cornersOnly.ja;
  return mode === ProcessingMode.LAN_VIDEO ? copy.lanVideo.ja : copy.jointsOnly.ja;
}
