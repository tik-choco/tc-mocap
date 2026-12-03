import { afterEach, expect, it, vi } from 'vitest';
import { readHandsEnabled, saveHandsEnabled } from './settings';

afterEach(() => vi.unstubAllGlobals());
it('defaults off, persists only the opt-in and restores it', () => {
  const values = new Map<string, string>();
  vi.stubGlobal('localStorage', { getItem: (key: string) => values.get(key), setItem: (key: string, value: string) => values.set(key, value) });
  expect(readHandsEnabled()).toBe(false);
  saveHandsEnabled(true); expect(readHandsEnabled()).toBe(true);
  saveHandsEnabled(false); expect(readHandsEnabled()).toBe(false);
  expect([...values.values()]).toEqual(['false']);
});
it('keeps session controls working when storage is blocked', () => {
  vi.stubGlobal('localStorage', { getItem: () => { throw new Error('Blocked'); }, setItem: () => { throw new Error('Blocked'); } });
  expect(readHandsEnabled()).toBe(false);
  expect(() => saveHandsEnabled(true)).not.toThrow();
});
