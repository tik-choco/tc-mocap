import { expect, it, vi } from 'vitest';
import { cameraLocks, controlConstraints, stabilizeCamera, type CameraSettings } from './controls';

function track(capabilities: object, settings: CameraSettings, apply?: (entry: Record<string, unknown>) => void) {
  const applyConstraints = vi.fn(async (constraints: { advanced: Record<string, unknown>[] }) => {
    const entry = constraints.advanced[0];
    if (apply) apply(entry); else Object.assign(settings, entry);
  });
  return { getCapabilities: () => capabilities, getSettings: () => settings, applyConstraints };
}
const mediaTrack = (mock: object) => mock as MediaStreamTrack;

it('applies independent advanced modes and freezes zoom at its actual value', async () => {
  const mock = track({ focusMode: ['continuous', 'manual'], exposureMode: ['manual'], whiteBalanceMode: ['manual'],
    zoom: { min: 1, max: 4 } }, { focusMode: 'continuous', zoom: 1.5 });
  await stabilizeCamera(mediaTrack(mock));
  expect(mock.applyConstraints.mock.calls.map(call => call[0])).toEqual([
    { advanced: [{ focusMode: 'manual' }] }, { advanced: [{ exposureMode: 'manual' }] },
    { advanced: [{ whiteBalanceMode: 'manual' }] }, { advanced: [{ zoom: 1.5 }] },
  ]);
  expect(cameraLocks(mock.getSettings())).toEqual({ focusLocked: true, exposureLocked: true, whiteBalanceLocked: true });
  expect(controlConstraints(mock.getSettings())).toEqual([]);
});

it('tries focus none when manual is ignored and reports only actual settings', async () => {
  const settings: CameraSettings = { focusMode: 'continuous', exposureMode: 'continuous' };
  const mock = track({ focusMode: ['manual', 'none'], exposureMode: ['manual'], whiteBalanceMode: ['manual'] }, settings,
    entry => { if (entry.focusMode === 'none') settings.focusMode = 'none'; });
  await stabilizeCamera(mediaTrack(mock));
  expect(cameraLocks(settings)).toEqual({ focusLocked: true, exposureLocked: false, whiteBalanceLocked: false });
  expect(controlConstraints(settings)).toEqual(['露出固定不可', 'ホワイトバランス固定不可']);
});

it('continues other controls after a rejected constraint', async () => {
  const settings: CameraSettings = {};
  const mock = track({ focusMode: ['manual'], exposureMode: ['manual'], whiteBalanceMode: ['manual'] }, settings,
    entry => { if (entry.focusMode) throw new Error('unsupported'); Object.assign(settings, entry); });
  await expect(stabilizeCamera(mediaTrack(mock))).resolves.toBeUndefined();
  expect(controlConstraints(settings)).toEqual(['フォーカス固定不可']);
  expect(mock.applyConstraints).toHaveBeenCalledTimes(3);
});

it('skips absent APIs and unsupported controls without assuming any lock', async () => {
  await expect(stabilizeCamera(mediaTrack({}))).resolves.toBeUndefined();
  const mock = track({ focusMode: ['continuous'], zoom: { min: 1, max: 4 } }, {});
  await stabilizeCamera(mediaTrack(mock));
  expect(mock.applyConstraints).not.toHaveBeenCalled();
  expect(controlConstraints(mock.getSettings())).toEqual(['フォーカス固定不可', '露出固定不可', 'ホワイトバランス固定不可']);
});
