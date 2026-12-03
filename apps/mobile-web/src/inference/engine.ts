import { copy } from '../ui/copy';
import type { PoseLandmarker } from '@mediapipe/tasks-vision';
import { infer, loadModel, type InferenceResult } from './model';

/** One transfer at a time; unsupported worker paths fall back to low-rate local inference. */
export class InferenceEngine {
  private worker?: Worker;
  private model?: PoseLandmarker;
  private closed = false;
  private useVideoFrame = typeof VideoFrame !== 'undefined';
  private useBitmap = typeof createImageBitmap !== 'undefined';
  private cancelRequest?: () => void;
  private warnedHands = false;
  mainThread = false;

  constructor(private warning: (message: string) => void) {}

  /** Feature detection includes worker creation and WASM initialization failures. */
  async initialize(): Promise<void> {
    if (typeof Worker !== 'undefined' && typeof OffscreenCanvas !== 'undefined' && (this.useBitmap || this.useVideoFrame)) {
      try {
        this.worker = new Worker(new URL('./worker.ts', import.meta.url), { type: 'module' });
        const reply = await this.request({ type: 'init', base: new URL('./', document.baseURI).href }, [], 30_000);
        this.warning(`${copy.workerInference.ja}${reply.delegate ?? 'CPU'}`);
        return;
      } catch { this.worker?.terminate(); this.worker = undefined; }
    }
    await this.fallback();
  }

  private async fallback(): Promise<void> {
    if (this.closed) throw new Error('Inference stopped');
    const loaded = await loadModel();
    if (this.closed) { loaded.model.close(); throw new Error('Inference stopped'); }
    this.model = loaded.model;
    this.mainThread = true;
    this.warning(`${copy.workerUnsupported.ja}${loaded.delegate}${copy.workerSlow.ja}`);
  }

  private request(message: object, transfers: Transferable[], timeoutMs = 8000): Promise<{ result?: InferenceResult; delegate?: string }> {
    return new Promise((resolve, reject) => {
      const worker = this.worker;
      if (!worker || this.closed) return reject(new Error('Inference stopped'));
      const fail = () => { clearTimeout(timer); this.cancelRequest = undefined; reject(new Error('Inference failed or stopped')); };
      const timer = setTimeout(fail, timeoutMs);
      this.cancelRequest = fail;
      worker.onmessage = (event: MessageEvent<{ type: string; result?: InferenceResult; delegate?: string }>) => {
        clearTimeout(timer);
        this.cancelRequest = undefined;
        if (event.data.type === 'error') reject(new Error('Inference failed'));
        else resolve(event.data);
      };
      worker.onerror = fail;
      try { worker.postMessage(message, transfers); }
      catch (error) { clearTimeout(timer); this.cancelRequest = undefined; reject(error); }
    });
  }

  /** The capture owner enforces one in-flight call, dropping other incoming frames. */
  async run(video: HTMLVideoElement, timestampMs: number, handsEnabled = false, context = '', budgetMs = 1000 / 30): Promise<InferenceResult> {
    if (this.closed) throw new Error('Inference stopped');
    if (this.worker) {
      let frame: VideoFrame | ImageBitmap | undefined;
      try {
        // VideoFrame timestamps here are an API input only, never sent as exposure time.
        if (this.useVideoFrame) frame = new VideoFrame(video, { timestamp: Math.round(timestampMs * 1000) });
        else frame = await createImageBitmap(video);
        if (this.closed) throw new Error('Inference stopped');
        const reply = await this.request({ type: 'frame', frame, timestampMs, handsEnabled, context, budgetMs }, [frame]);
        if (!reply.result) throw new Error('Missing inference result');
        this.handWarning(handsEnabled && !!reply.result.handsUnavailable);
        return reply.result;
      } catch {
        // Terminate before fallback so no second inference can overlap this one.
        this.worker?.terminate(); this.worker = undefined;
        await this.fallback();
        throw new Error('転送経路を変更しました。次のフレームから低頻度で再開します。');
      } finally { frame?.close(); }
    }
    if (!this.model) throw new Error('Model unavailable');
    this.handWarning(handsEnabled);
    return { ...infer(this.model, video, timestampMs), handsUnavailable: handsEnabled };
  }

  private handWarning(unavailable: boolean): void {
    if (unavailable && !this.warnedHands) this.warning(copy.handsWarning.ja);
    this.warnedHands = unavailable;
  }

  /** Release computation independently of capture tracks. */
  close(): void {
    this.closed = true; this.cancelRequest?.(); this.worker?.terminate(); this.model?.close();
    this.worker = undefined; this.model = undefined;
  }
}
