import { validateBoard } from './detector';
import type { BoardSpec, CalibrationFeedback } from '../gen/mocap/v1/mocap_pb';

/** A single in-flight frame; no image leaves the detector worker. */
export class CalibrationEngine {
  private worker = new Worker(new URL('./worker.ts', import.meta.url), { type: 'module' });
  private pending?: { resolve: (corners: { id: number; u: number; v: number }[]) => void; reject: (error: Error) => void };
  private timer?: ReturnType<typeof setTimeout>;
  private closed = false;

  constructor() {
    this.worker.onmessage = event => {
      if (!this.pending) return;
      clearTimeout(this.timer);
      const pending = this.pending; this.pending = undefined;
      if (event.data.type === 'error') pending.reject(new Error('Board detection failed'));
      else pending.resolve(event.data.corners ?? []);
    };
    this.worker.onerror = () => this.close();
  }

  private request(message: object, transfer: Transferable[] = []): Promise<{ id: number; u: number; v: number }[]> {
    if (this.pending || this.closed) return Promise.reject(new Error('Detector unavailable'));
    return new Promise((resolve, reject) => {
      this.pending = { resolve, reject };
      this.timer = setTimeout(() => this.close(), 10_000);
      this.worker.postMessage(message, transfer);
    });
  }

  async initialize(): Promise<void> {
    await this.request({ type: 'init', url: new URL('./charuco.wasm', document.baseURI).href });
  }
  async run(video: HTMLVideoElement, board: BoardSpec): Promise<{ id: number; u: number; v: number }[]> {
    validateBoard(board);
    // ABI refines on the original image; its internal marker search is downscaled.
    const frame = await createImageBitmap(video);
    if (this.closed) { frame.close(); throw new Error('Detector closed'); }
    try { return await this.request({ type: 'frame', frame, board }, [frame]); }
    catch (error) { frame.close(); throw error; }
  }
  close(): void {
    this.closed = true; clearTimeout(this.timer); this.worker.terminate();
    this.pending?.reject(new Error('Detector stopped')); this.pending = undefined;
  }
}

const hints: Record<string, string> = {
  TiltMore: 'ボードを少し傾けてください', MoveToEdges: 'ボードを画面の端へ動かしてください',
  MoveCloser: 'ボードを少し近づけてください', MoveFarther: 'ボードを少し離してください',
  HoldStill: 'ボードを静止させてください', ShowBoard: 'ボード全体をカメラに見せてください',
  MoreViews: '位置と傾きを変えてください', Done: '校正が完了しました',
};
const stages: Record<string, string> = { intrinsics: '内部校正', world: '配置校正', fitting: '計算中', done: '完了', failed: '失敗' };
export function feedbackText(feedback: CalibrationFeedback): string {
  return `${stages[feedback.stage] ?? '校正中'} / カバー率 ${Math.round(Math.max(0, Math.min(1, feedback.coverage || 0)) * 100)}% — ${hints[feedback.hint] ?? 'PCの案内に従ってボードを動かしてください'}`;
}
