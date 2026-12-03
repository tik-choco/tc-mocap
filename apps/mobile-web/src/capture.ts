import { create } from '@bufbuild/protobuf';
import { Affine2DSchema, CameraDescriptorSchema, HealthSchema, Pose2DFrameSchema, CalibrationObservationSchema, BoardCornerSchema, type CalibrationControl, type CameraDescriptor } from './gen/mocap/v1/mocap_pb';
import { CalibrationEngine } from './calibration/engine';
import { validateBoard } from './calibration/detector';
import { cropToImage, orientation } from './coordinates';
import { mapJoints } from './joints';
import { mapDetails } from './details';
import type { DisplayFrame } from './ui/framing';
import { InferenceEngine } from './inference/engine';
import { JOINT_SCHEMA_ID, MODEL_ID, MODEL_REVISION } from './inference/model';
import { envelope } from './protocol/wire';
import type { DeviceClient } from './protocol/client';
import { DEVICE_CLOCK_A, frameTime, millisecondsToNs, type FrameMetadata } from './time';
import { stabilizeCamera, cameraLocks, controlConstraints, type CameraSettings } from './controls';

/** Actual settings and current device state exposed to the UI. */
export interface CaptureStatus { active: boolean; calibrating: boolean; width: number; height: number; fps: number; inferenceMs: number; reason: string; constraints: string[] }

/** Camera lifecycle, latest-frame scheduling and privacy-limited observation output. */
export class Capture {
  private stream?: MediaStream;
  private track?: MediaStreamTrack;
  private engine?: InferenceEngine;
  private watchdog?: ReturnType<typeof setInterval>;
  private frameCallback?: number;
  private raf?: number;
  private generation = 0;
  private busy = false;
  private active = false;
  private epoch = 0;
  private sequence = 0n;
  private dropped = 0;
  private lastFrame = 0;
  private lastInference = -Infinity;
  private lastMediaTime = -1;
  private presentedFrames = 0;
  private descriptor?: CameraDescriptor;
  private wakeLock?: WakeLockSentinel;
  private captureCount = 0;
  private inferenceCount = 0;
  private measuredSince = 0;
  private measuredCaptureFps = 0;
  private measuredInferenceFps = 0;
  private consecutiveErrors = 0;
  private sourceDevice = '';
  private sourceZoom?: number;
  private handsEnabled = false;
  private handsRevision = 0;
  private calibration?: { control: CalibrationControl; engine: CalibrationEngine; ready: boolean; lastFrame: number };

  /** Only the exact active camera/epoch can enter board detection mode. */
  setCalibration(control: CalibrationControl): void {
    if (control.cameraIndex !== 0 || control.cameraEpoch !== this.descriptor?.cameraEpoch) return;
    this.endCalibration();
    if (!control.enabled || !this.active || !this.client.ready) { this.report(''); return; }
    try {
      if (!control.board || !Number.isFinite(control.maxRateHz) || control.maxRateHz <= 0) throw new Error('Invalid control');
      validateBoard(control.board);
      const state: NonNullable<Capture['calibration']> = { control, engine: new CalibrationEngine(), ready: false, lastFrame: -Infinity };
      this.calibration = state;
      this.report('ボード検出を準備中');
      void state.engine.initialize().then(() => {
        if (this.calibration === state) { state.ready = true; this.report(''); }
      }).catch(() => { if (this.calibration === state) this.stop('校正検出器を起動できません。'); });
    } catch { this.stop('校正指示が不正です。'); }
  }

  private endCalibration(): void { this.calibration?.engine.close(); this.calibration = undefined; }

  /** Opt-in only; suppress in-flight finger results immediately after a change. */
  setHandsEnabled(enabled: boolean): void {
    if (enabled !== this.handsEnabled) ++this.handsRevision;
    this.handsEnabled = enabled;
  }

  constructor(private video: HTMLVideoElement, private client: DeviceClient,
    private update: (status: CaptureStatus) => void, private warning: (text: string) => void,
    private display: (frame: DisplayFrame) => void = () => {}) {
    document.addEventListener('visibilitychange', () => { if (document.hidden) this.stop('画面が非表示になったため停止しました。'); });
    window.addEventListener('pagehide', () => this.stop('ページを閉じました。'));
  }

  /** Explicit user start; never request audio or infer requested settings as actual. */
  async start(): Promise<void> {
    this.stop('撮影準備中');
    if (!this.client.ready) throw new Error('PCへの認証済み接続が必要です。');
    if (document.hidden) throw new Error('画面を表示してから開始してください。');
    const generation = ++this.generation;
    let stream: MediaStream | undefined;
    try {
      stream = await navigator.mediaDevices.getUserMedia({ video: {
        facingMode: 'environment', width: { ideal: 1280 }, height: { ideal: 720 }, frameRate: { ideal: 30 },
      }, audio: false });
      if (generation !== this.generation) { stream.getTracks().forEach(track => track.stop()); return; }
      this.stream = stream;
      this.track = stream.getVideoTracks()[0];
      if (!this.track) throw new Error('カメラ映像がありません。');
      this.track.addEventListener('mute', () => this.stop('カメラ映像が中断されました。'), { once: true });
      this.track.addEventListener('ended', () => this.stop('カメラが終了しました。'), { once: true });
      await stabilizeCamera(this.track);
      if (generation !== this.generation) return;
      this.active = true;
      this.report('カメラと端末内推論を準備中');
      this.video.srcObject = stream;
      await this.video.play();
      if (generation !== this.generation) return;
      this.refreshDescriptor(true);
      this.report('端末内推論を準備中');
      const engine = this.engine = new InferenceEngine(this.warning);
      await engine.initialize();
      if (generation !== this.generation) { engine.close(); return; }
      this.active = true;
      this.lastFrame = performance.now();
      this.lastInference = -Infinity;
      this.lastMediaTime = -1;
      this.presentedFrames = 0;
      this.captureCount = this.inferenceCount = 0;
      this.consecutiveErrors = 0;
      this.measuredSince = performance.now();
      this.report('');
      this.schedule(generation);
      this.watchdog = setInterval(() => {
        if (performance.now() - this.lastFrame > 2500) this.stop('フレーム停止を検出しました。');
        else this.sendHealth();
      }, 1000);
      if ('wakeLock' in navigator) {
        try {
          const lock = await navigator.wakeLock.request('screen');
          if (generation !== this.generation) await lock.release(); else this.wakeLock = lock;
        } catch { this.warning('画面点灯の維持は利用できません。画面ロックや背景での撮影は保証されません。'); }
      }
    } catch {
      if (generation === this.generation) this.stop('撮影を開始できません。カメラ権限・ローカルモデル・WASMを確認してください。');
      stream?.getTracks().forEach(track => track.stop());
      throw new Error('撮影を開始できません。カメラ権限・ローカルモデル・WASMを確認してください。');
    }
  }

  private refreshDescriptor(force = false): void {
    if (!this.track) return;
    const settings = this.track.getSettings() as CameraSettings;
    const locks = cameraLocks(settings);
    const width = settings.width;
    const height = settings.height;
    if (!width || !height) throw new Error('実際の撮影解像度を取得できません。');
    if ((this.video.videoWidth && this.video.videoWidth !== width) || (this.video.videoHeight && this.video.videoHeight !== height)) {
      throw new Error('ブラウザ映像と実撮影設定が一致しません。再開始が必要です。');
    }
    // Screen angle is metadata. The browser-delivered video raster is the
    // calibration image; no extra rotation or CSS mirror is applied to inference.
    const angle = orientation(screen.orientation?.angle ?? 0);
    if (force || width !== this.descriptor?.width || height !== this.descriptor?.height || angle !== this.descriptor?.orientation ||
        (settings.facingMode ?? '') !== this.descriptor?.facing || (settings.frameRate ?? 0) !== this.descriptor?.fps ||
        (settings.deviceId ?? '') !== this.sourceDevice || settings.zoom !== this.sourceZoom ||
        locks.focusLocked !== this.descriptor?.focusLocked || locks.exposureLocked !== this.descriptor?.exposureLocked ||
        locks.whiteBalanceLocked !== this.descriptor?.whiteBalanceLocked) {
      this.epoch++;
      this.sourceDevice = settings.deviceId ?? '';
      this.sourceZoom = settings.zoom;
      this.descriptor = create(CameraDescriptorSchema, { cameraIndex: 0, cameraEpoch: this.epoch,
        width, height, fps: settings.frameRate ?? 0, orientation: angle, previewMirrored: false,
        facing: settings.facingMode ?? '', intrinsicsRevision: 0,
        ...locks,
      });
      this.endCalibration();
      this.sendDescriptor();
    }
  }

  /** Re-send current metadata after every authenticated reconnect. */
  sendDescriptor(): void {
    if (this.descriptor && this.track) this.client.send(envelope({ case: 'cameraDescriptor', value: this.descriptor }));
    this.sendHealth();
  }

  private schedule(generation: number): void {
    if (!this.active || generation !== this.generation) return;
    if (typeof this.video.requestVideoFrameCallback === 'function') {
      this.frameCallback = this.video.requestVideoFrameCallback((now, metadata) => {
        this.schedule(generation);
        const missed = this.presentedFrames ? Math.max(0, metadata.presentedFrames - this.presentedFrames - 1) : 0;
        this.presentedFrames = metadata.presentedFrames;
        this.dropped = Math.min(0xffffffff, this.dropped + missed);
        this.onFrame(generation, now, metadata as FrameMetadata);
      });
    } else {
      this.raf = requestAnimationFrame(now => {
        this.schedule(generation);
        if (this.video.currentTime === this.lastMediaTime) return;
        this.lastMediaTime = this.video.currentTime; // Deduplication only, never an exposure timestamp.
        this.onFrame(generation, now);
      });
    }
  }

  private onFrame(generation: number, now: number, metadata?: FrameMetadata): void {
    if (!this.active || generation !== this.generation || this.track?.muted || document.hidden) return;
    this.lastFrame = now;
    this.captureCount++;
    if (metadata?.captureTime !== undefined && !this.client.captureTimeAvailable) {
      this.client.captureTimeAvailable = true; this.client.sendCapabilities();
    }
    if (this.busy || !this.client.ready || (this.engine?.mainThread && now - this.lastInference < 200)) { this.drop(); return; }
    this.busy = true;
    this.lastInference = now;
    void this.processFrame(generation, now, metadata).finally(() => { if (generation === this.generation) this.busy = false; });
  }

  private async processFrame(generation: number, now: number, metadata?: FrameMetadata): Promise<void> {
    let calibrationAttempt: typeof this.calibration;
    try {
      this.refreshDescriptor();
      const descriptor = this.descriptor;
      const engine = this.engine;
      if (!descriptor || !engine) return;
      const sessionId = this.client.sessionId;
      const time = frameTime(metadata, now);
      const calibration = this.calibration;
      calibrationAttempt = calibration;
      if (calibration) {
        if (!calibration.ready || !calibration.control.board || now - calibration.lastFrame < 1000 / Math.min(5, calibration.control.maxRateHz)) return;
        calibration.lastFrame = now;
        const corners = await calibration.engine.run(this.video, calibration.control.board);
        if (!this.active || generation !== this.generation || !this.client.ready || this.calibration !== calibration || sessionId !== this.client.sessionId) return;
        this.refreshDescriptor();
        if (this.calibration !== calibration || descriptor.cameraEpoch !== this.descriptor?.cameraEpoch) return;
        if (corners.length) this.client.send(envelope({ case: 'calibrationObservation', value: create(CalibrationObservationSchema, {
          cameraIndex: 0, cameraEpoch: descriptor.cameraEpoch, sequence: ++this.sequence, sourceClockId: DEVICE_CLOCK_A,
          frameTimestampNs: time.ns, boardId: calibration.control.board.boardId,
          corners: corners.map(corner => create(BoardCornerSchema, corner)),
        }) }));
        this.report(''); return;
      }
      const handsRevision = this.handsRevision;
      const result = await engine.run(this.video, now, this.handsEnabled, `${descriptor.cameraEpoch}:${handsRevision}`, 1000 / (descriptor.fps || 30));
      if (!this.active || generation !== this.generation || !this.client.ready || this.calibration || sessionId !== this.client.sessionId) return;
      this.refreshDescriptor();
      if (descriptor.cameraEpoch !== this.descriptor?.cameraEpoch) { this.drop(); return; }
      // Full source input: crop_to_image is explicitly identity in source pixels.
      const affine = cropToImage({ sourceWidth: descriptor.width, sourceHeight: descriptor.height,
        modelWidth: descriptor.width, modelHeight: descriptor.height, rotation: 0 });
      // Check freshness again after worker transfer, using its original main-clock timestamp.
      const handAge = performance.now() - (result.handsTimestampMs ?? -Infinity);
      const frame = create(Pose2DFrameSchema, {
        sessionId, cameraIndex: 0, cameraEpoch: descriptor.cameraEpoch, sequence: ++this.sequence,
        modelId: MODEL_ID, modelRevision: MODEL_REVISION, jointSchemaId: JOINT_SCHEMA_ID, personTrackId: 1,
        sourceClockId: DEVICE_CLOCK_A, frameTimestampNs: time.ns, timestampKind: time.kind,
        timestampUncertaintyUs: time.uncertaintyUs,
        inferenceEndNs: millisecondsToNs(Math.max(0, result.endedAtMs + (result.timeOriginMs - performance.timeOrigin))),
        imageWidth: descriptor.width, imageHeight: descriptor.height, orientation: descriptor.orientation,
        cropToImage: create(Affine2DSchema, affine), intrinsicsRevision: 0,
        joints: mapJoints(result.points, descriptor.width, descriptor.height, affine),
        details: mapDetails(result.details ?? [], this.handsEnabled && handsRevision === this.handsRevision && handAge >= 0 && handAge < 100 ? result.hands ?? [] : [],
          descriptor.width, descriptor.height, affine),
        inferenceUs: Math.min(0xffffffff, result.inferenceUs), droppedFrames: this.dropped,
      });
      if (this.client.send(envelope({ case: 'pose2dFrame', value: frame }))) this.dropped = 0; else this.drop();
      // UI receives a copy and cannot mutate the protocol observation.
      try {
        this.display({ width: descriptor.width, height: descriptor.height, mirrored: descriptor.previewMirrored,
          points: frame.joints.map(({ joint, u, v, score }) => ({ joint, u, v, score })),
          details: frame.details.map(({ joint, u, v, score }) => ({ joint, u, v, score })) });
      } catch { /* Display failure must not interrupt observation output. */ }
      this.inferenceCount++;
      this.consecutiveErrors = 0;
      this.report(this.handsEnabled && result.handsUnavailable ? '指検出は利用不可。身体の撮影は続けます。' : '', result.inferenceUs / 1000);
    } catch {
      if (calibrationAttempt && this.calibration !== calibrationAttempt) return;
      this.drop();
      if (generation === this.generation) {
        this.consecutiveErrors++;
        if (this.engine?.mainThread && this.consecutiveErrors < 3) this.warning('推論経路を再確認しています。連続失敗時は停止して再開してください。');
        else this.stop('推論エラーのため停止しました。');
      }
    }
  }

  private drop(): void { this.dropped = Math.min(0xffffffff, this.dropped + 1); }

  private report(reason: string, inferenceMs = 0): void {
    this.update({ active: this.active, calibrating: !!this.calibration, width: this.descriptor?.width ?? 0, height: this.descriptor?.height ?? 0,
      fps: this.descriptor?.fps ?? 0, inferenceMs, reason,
      constraints: this.track ? controlConstraints(this.track.getSettings() as CameraSettings) : [] });
  }

  /** Health immediately reports stopped observations; no image or identity is included. */
  sendHealth(): void {
    const elapsed = performance.now() - this.measuredSince;
    if (elapsed >= 1000) {
      this.measuredCaptureFps = this.captureCount * 1000 / elapsed;
      this.measuredInferenceFps = this.inferenceCount * 1000 / elapsed;
      this.captureCount = this.inferenceCount = 0;
      this.measuredSince = performance.now();
    }
    this.client.send(envelope({ case: 'health', value: create(HealthSchema, {
      captureFps: this.active ? this.measuredCaptureFps : 0, inferenceFps: this.active ? this.measuredInferenceFps : 0,
      queueDepth: this.busy ? 1 : 0, pageVisible: !document.hidden,
      trackLive: this.active && this.track?.readyState === 'live' && !this.track.muted,
    }) }));
  }

  /** Stop transmission first, then release every track and inference resource. */
  stop(reason = '撮影停止中'): void {
    this.active = false;
    this.endCalibration();
    this.generation++;
    this.busy = false;
    clearInterval(this.watchdog);
    if (this.frameCallback !== undefined) this.video.cancelVideoFrameCallback(this.frameCallback);
    if (this.raf !== undefined) cancelAnimationFrame(this.raf);
    this.stream?.getTracks().forEach(track => track.stop());
    this.stream = undefined; this.track = undefined;
    this.video.pause(); this.video.srcObject = null;
    this.engine?.close(); this.engine = undefined;
    void this.wakeLock?.release().catch(() => {}); this.wakeLock = undefined;
    this.sendHealth();
    this.report(reason);
  }
}
