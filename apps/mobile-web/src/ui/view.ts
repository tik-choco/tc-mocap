import { copy } from './copy';
export interface ScreenInput {
  linked: boolean; ready: boolean; reconnecting: boolean; connection: string;
  sas: string; active: boolean; starting: boolean; calibrating: boolean; error: string;
}

/** Derive one primary action; stopping takes precedence over every error. */
export function screen(s: ScreenInput) {
  if (s.active || s.starting) return {
    kind: s.calibrating ? 'calibrating' : 'capturing', step: 3,
    title: s.calibrating ? copy.calibrating.ja : s.starting ? copy.starting.ja : copy.capturing.ja,
    guidance: s.calibrating ? copy.boardGuidance.ja : copy.captureGuidance.ja,
    action: 'stop', label: copy.stop.ja, disabled: false,
  } as const;
  if (s.error || /失敗|停止されました/.test(s.connection) && !/再試行中/.test(s.connection)) return {
    kind: 'error', step: s.linked ? 2 : 1, title: copy.checkConnection.ja,
    guidance: s.error || copy.retryGuidance.ja,
    action: s.ready ? 'start' : 'retry', label: s.ready ? copy.retryCapture.ja : copy.retryConnection.ja, disabled: false,
  } as const;
  if (s.ready) return { kind: 'ready', step: 3, title: copy.ready.ja, guidance: copy.readyGuidance.ja, action: 'start', label: copy.start.ja, disabled: false } as const;
  if (s.sas) return { kind: 'sas', step: 2, title: copy.verify.ja, guidance: copy.verifyGuidance.ja, action: 'wait', label: copy.waitingApproval.ja, disabled: true } as const;
  if (s.linked) return { kind: 'connecting', step: s.reconnecting ? 3 : 2, title: s.reconnecting ? copy.reconnecting.ja : copy.connecting.ja, guidance: copy.connectingGuidance.ja, action: 'wait', label: copy.waitingConnection.ja, disabled: true } as const;
  return { kind: 'unpaired', step: 1, title: copy.unpaired.ja, guidance: copy.qrInstructions.ja, action: 'instructions', label: copy.showInstructions.ja, disabled: false } as const;
}
