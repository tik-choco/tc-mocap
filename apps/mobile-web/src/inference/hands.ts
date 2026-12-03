import type { HandLandmarker, ImageSource } from '@mediapipe/tasks-vision';
import { assetUrl } from '../privacy';
import { assignHands } from '../details';
import type { Landmark2D, SelectedLandmark } from '../joints';

export const HAND_MODEL_ID = 'mediapipe-hand-landmarker';
export const HAND_MODEL_PATH = './models/hand_landmarker.task';

/** Same pinned package and local WASM/model origin as pose inference. */
export async function loadHandModel(): Promise<HandLandmarker> {
  const { FilesetResolver, HandLandmarker } = await import('@mediapipe/tasks-vision');
  const files = await FilesetResolver.forVisionTasks(assetUrl('./wasm').href);
  const options = { runningMode: 'VIDEO' as const, numHands: 2 };
  const canvas = new OffscreenCanvas(1, 1);
  try {
    if (!canvas.getContext('webgl2')) throw new Error('GPU unavailable');
    return await HandLandmarker.createFromOptions(files, {
      ...options, canvas, baseOptions: { modelAssetPath: assetUrl(HAND_MODEL_PATH).href, delegate: 'GPU' },
    });
  } catch {
    return HandLandmarker.createFromOptions(files, {
      ...options, canvas: new OffscreenCanvas(1, 1),
      baseOptions: { modelAssetPath: assetUrl(HAND_MODEL_PATH).href, delegate: 'CPU' },
    });
  }
}

type HandModel = Pick<HandLandmarker, 'detectForVideo' | 'close'>;

/** Optional worker-only computation; failures never abort the body result. */
export class HandInference {
  private model?: HandModel;
  private enabled = false;
  private generation = 0;
  private failed = false;
  private context = '';
  private frame = 0;
  private every = 1;
  private cached?: { timestamp: number; hands: Landmark2D[][] };

  constructor(private load: () => Promise<HandModel> = loadHandModel, private now = () => performance.now()) {}

  run(input: ImageSource, timestamp: number, pose: SelectedLandmark[], width: number, height: number,
    enabled: boolean, context: string, poseMs: number, budgetMs: number): { hands: SelectedLandmark[]; handsUnavailable: boolean; handsTimestampMs?: number } {
    const start = this.now();
    if (enabled !== this.enabled) {
      this.close(); this.enabled = enabled;
      if (enabled) {
        const generation = this.generation;
        // Do not wait for optional model creation before returning body points.
        void this.load().then(model => {
          if (this.generation !== generation) model.close(); else this.model = model;
        }).catch(() => { if (this.generation === generation) this.failed = true; });
      }
    }
    if (!enabled) return { hands: [], handsUnavailable: false };
    if (context !== this.context) { this.context = context; this.cached = undefined; this.frame = 0; this.every = 1; }
    if (this.model && this.frame++ % this.every === 0) {
      try {
        const result = this.model.detectForVideo(input, timestamp);
        this.cached = { timestamp, hands: result.landmarks.slice(0, 2).map(hand => hand.map(p => ({ x: p.x, y: p.y }))) };
        const handMs = this.now() - start;
        this.every = Math.min(30, Math.max(1, Math.ceil(handMs / Math.max(1, budgetMs - poseMs))));
      } catch {
        this.model.close(); this.model = undefined; this.cached = undefined; this.failed = true;
      }
    }
    const age = this.cached ? timestamp - this.cached.timestamp + poseMs + this.now() - start : Infinity;
    const points = this.cached && age >= 0 && age < 100 ? assignHands(this.cached.hands, pose, width, height) : [];
    return { hands: points, handsUnavailable: this.failed,
      ...(points.length && this.cached ? { handsTimestampMs: this.cached.timestamp } : {}) };
  }

  close(): void {
    ++this.generation; this.model?.close(); this.model = undefined;
    this.enabled = false; this.failed = false; this.cached = undefined;
    this.frame = 0; this.every = 1;
  }
}
