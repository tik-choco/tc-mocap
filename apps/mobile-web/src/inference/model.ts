import { assetUrl } from '../privacy';
import { selectLandmarks } from '../joints';
import { selectDetails } from '../details';
import type { ImageSource, PoseLandmarker } from '@mediapipe/tasks-vision';

export const MODEL_ID = 'mediapipe-pose-landmarker-lite';
export const MODEL_REVISION = 'float16-1';
export const JOINT_SCHEMA_ID = 'mocap-semantic-v1';
export const MODEL_PATH = './models/pose_landmarker_lite.task';

/** Instantiate from local assets, testing GPU creation before CPU fallback. */
export async function loadModel(): Promise<{ model: PoseLandmarker; delegate: 'GPU' | 'CPU' }> {
  const { FilesetResolver, PoseLandmarker } = await import('@mediapipe/tasks-vision');
  const files = await FilesetResolver.forVisionTasks(assetUrl('./wasm').href);
  const canvas = typeof document === 'undefined' ? new OffscreenCanvas(1, 1) : document.createElement('canvas');
  const options = { runningMode: 'VIDEO' as const, numPoses: 1, outputSegmentationMasks: false, canvas };
  try {
    if (!canvas.getContext('webgl2')) throw new Error('GPU unavailable');
    const model = await PoseLandmarker.createFromOptions(files, {
      ...options, baseOptions: { modelAssetPath: assetUrl(MODEL_PATH).href, delegate: 'GPU' },
    });
    return { model, delegate: 'GPU' };
  } catch {
    const cpuCanvas = typeof document === 'undefined' ? new OffscreenCanvas(1, 1) : document.createElement('canvas');
    const model = await PoseLandmarker.createFromOptions(files, {
      ...options, canvas: cpuCanvas, baseOptions: { modelAssetPath: assetUrl(MODEL_PATH).href, delegate: 'CPU' },
    });
    return { model, delegate: 'CPU' };
  }
}

/** Only allowlisted 2D values leave inference; world landmarks are never retained. */
export function infer(model: PoseLandmarker, frame: ImageSource, timestampMs: number): InferenceResult {
  const start = performance.now();
  const result = model.detectForVideo(frame, timestampMs);
  try {
    return { points: selectLandmarks(result.landmarks[0] ?? []), details: selectDetails(result.landmarks[0] ?? []),
      inferenceUs: Math.max(0, Math.round((performance.now() - start) * 1000)),
      endedAtMs: performance.now(), timeOriginMs: performance.timeOrigin,
    };
  } finally { result.close(); }
}

/** Bounded worker output excludes images, z and world coordinates. */
export interface InferenceResult {
  points: ReturnType<typeof selectLandmarks>;
  details?: ReturnType<typeof selectDetails>;
  hands?: ReturnType<typeof selectDetails>;
  handsTimestampMs?: number;
  handsUnavailable?: boolean;
  inferenceUs: number;
  endedAtMs: number;
  timeOriginMs: number;
}
