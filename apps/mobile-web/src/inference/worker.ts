import { installNetworkGuard, setAssetBase } from '../privacy';
import { infer, loadModel } from './model';
import { HandInference } from './hands';
import type { PoseLandmarker } from '@mediapipe/tasks-vision';

installNetworkGuard();
let model: PoseLandmarker | undefined;
const hands = new HandInference();
globalThis.onmessage = async (event: MessageEvent<{ type: string; base?: string; frame?: ImageBitmap | VideoFrame; timestampMs?: number; handsEnabled?: boolean; context?: string; budgetMs?: number }>) => {
  const { type, frame, timestampMs, base } = event.data;
  try {
    if (type === 'init') {
      if (base) setAssetBase(base);
      const loaded = await loadModel();
      model = loaded.model;
      globalThis.postMessage({ type: 'ready', delegate: loaded.delegate });
    } else if (type === 'frame' && model && frame && timestampMs !== undefined) {
      const result = infer(model, frame, timestampMs);
      const width = 'displayWidth' in frame ? frame.displayWidth : frame.width;
      const height = 'displayHeight' in frame ? frame.displayHeight : frame.height;
      const details = hands.run(frame, timestampMs, result.details ?? [], width, height,
        !!event.data.handsEnabled, event.data.context ?? '', result.inferenceUs / 1000, event.data.budgetMs ?? 1000 / 30);
      globalThis.postMessage({ type: 'result', result: { ...result, ...details,
        inferenceUs: Math.max(0, Math.round((performance.now() - result.endedAtMs) * 1000)) + result.inferenceUs,
        endedAtMs: performance.now() } });
    } else { throw new Error('Invalid worker state'); }
  } catch { globalThis.postMessage({ type: 'error' }); }
  finally { frame?.close(); }
};
