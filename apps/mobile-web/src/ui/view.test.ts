import { expect, it } from 'vitest';
import { screen, type ScreenInput } from './view';
const initial: ScreenInput = { linked: false, ready: false, reconnecting: false, connection: '', sas: '', active: false, starting: false, calibrating: false, error: '' };
it('guides QR, connection, SAS, approval and explicit camera start in order', () => {
  expect(screen(initial)).toMatchObject({ kind: 'unpaired', step: 1, action: 'instructions' });
  expect(screen({ ...initial, linked: true })).toMatchObject({ kind: 'connecting', step: 2, disabled: true });
  expect(screen({ ...initial, linked: true, sas: '000123' })).toMatchObject({ kind: 'sas', step: 2, disabled: true });
  expect(screen({ ...initial, ready: true, sas: '000123' })).toMatchObject({ kind: 'ready', step: 3, action: 'start' });
});
it('keeps stop operable while starting, capturing, calibrating, disconnected or failing', () => {
  for (const extra of [{ starting: true }, { active: true }, { active: true, calibrating: true }]) {
    expect(screen({ ...initial, ...extra, error: 'failure' })).toMatchObject({ action: 'stop', disabled: false, step: 3 });
  }
  expect(screen({ ...initial, active: true, calibrating: true }).kind).toBe('calibrating');
});
it('distinguishes ongoing reconnect from terminal errors and offers recovery', () => {
  expect(screen({ ...initial, linked: true, reconnecting: true, connection: '失敗: PCへ接続できません。同じLANで再試行中' })).toMatchObject({ kind: 'connecting', title: '再接続中' });
  for (const connection of ['失敗: authentication', 'PCから停止されました']) {
    expect(screen({ ...initial, linked: true, connection })).toMatchObject({ kind: 'error', action: 'retry' });
  }
  expect(screen({ ...initial, ready: true, error: 'カメラ権限を確認' })).toMatchObject({ kind: 'error', action: 'start', guidance: 'カメラ権限を確認' });
});
