import { readFileSync, readdirSync } from 'node:fs';
import { join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { runInNewContext } from 'node:vm';
import { afterEach, expect, it, vi } from 'vitest';
import { installNetworkGuard, localUrl, u64String } from './privacy';

afterEach(() => vi.unstubAllGlobals());
it('allows only the serving origin, without credentials or cross-origin redirects', async () => {
  const origin = 'https://192.0.2.1:8443';
  expect(localUrl('/models/local.task', origin).origin).toBe(origin);
  expect(() => localUrl('https://example.com/model.task', origin)).toThrow();
  expect(() => localUrl('https://192.0.2.1/model.task', origin)).toThrow();
  expect(() => localUrl('https://user@192.0.2.1:8443/', origin)).toThrow();
  vi.stubGlobal('location', { origin });
  const fetch = vi.fn().mockResolvedValue(new Response());
  const beacon = vi.fn();
  vi.stubGlobal('fetch', fetch);
  vi.stubGlobal('navigator', { sendBeacon: beacon });
  installNetworkGuard();
  await expect(globalThis.fetch('https://example.com/metrics')).rejects.toThrow();
  expect(fetch).not.toHaveBeenCalled();
  await globalThis.fetch('/wasm/local.wasm');
  expect(fetch).toHaveBeenCalledWith('/wasm/local.wasm', { redirect: 'error' });
  expect(navigator.sendBeacon('/metrics')).toBe(false);
  expect(beacon).not.toHaveBeenCalled();
});
it('keeps every identifier in canonical u64 string form', () => {
  expect(u64String('18446744073709551615')).toBe('18446744073709551615');
  for (const bad of [123, '01', '-1', '18446744073709551616', '1e3']) expect(() => u64String(bad)).toThrow();
});
it('allows only the exact relay-list GET in the window, with redirects and credentials disabled', async () => {
  vi.stubGlobal('location', { origin: 'https://example.com' });
  const fetch = vi.fn().mockResolvedValue(new Response());
  vi.stubGlobal('fetch', fetch); vi.stubGlobal('navigator', {});
  installNetworkGuard(true);
  await globalThis.fetch('https://data.tik-choco.com/server/relays.json');
  expect(fetch).toHaveBeenCalledWith('https://data.tik-choco.com/server/relays.json', { credentials: 'omit', redirect: 'error' });
  await expect(globalThis.fetch('https://data.tik-choco.com/server/relays.json', { method: 'POST', body: 'payload' })).rejects.toThrow();
  await expect(globalThis.fetch('https://data.tik-choco.com/server/other.json')).rejects.toThrow();
  expect(fetch).toHaveBeenCalledOnce();
});
it('scans source for external URL literals and audio enablement', () => {
  const root = fileURLToPath(new URL('./', import.meta.url));
  function scan(directory: string): void {
    for (const entry of readdirSync(directory, { withFileTypes: true })) {
      const path = join(directory, entry.name);
      if (entry.isDirectory()) scan(path);
      else if (/\.(ts|js|css)$/.test(entry.name) && !entry.name.endsWith('.test.ts')) {
        const source = readFileSync(path, 'utf8').replace(/\/\*[\s\S]*?\*\/|^\s*\/\/.*$/gm, '');
        expect(source.replaceAll('https://data.tik-choco.com/server/relays.json', ''), entry.name).not.toMatch(/https?:\/\//);
        expect(source, entry.name).not.toMatch(/audio\s*:\s*true/);
      }
    }
  }
  scan(root);
});
it('service worker caches static assets only and refuses external requests', () => {
  const source = readFileSync(new URL('../public/sw.js', import.meta.url), 'utf8');
  const events: Record<string, (event: unknown) => void> = {};
  const context = { URL, Response, self: { location: { origin: 'https://192.0.2.1', href: 'https://192.0.2.1/app/sw.js' },
    addEventListener: (name: string, handler: (event: unknown) => void) => { events[name] = handler; } } };
  const staticCheck = runInNewContext(source + '\nisStatic;', context) as (url: URL) => boolean;
  for (const path of ['/api/pair/status', '/ws/device', '/models/local.task', '/api/asset.js', '/?k=secret']) {
    expect(staticCheck(new URL(path, context.self.location.origin))).toBe(false);
  }
  expect(staticCheck(new URL('/app/assets/main-ab12.js', context.self.location.origin))).toBe(true);
  expect(staticCheck(new URL('/app/models/hand_landmarker.task', context.self.location.origin))).toBe(true);
  expect(staticCheck(new URL('/app/models/pose_landmarker_lite.task', context.self.location.origin))).toBe(true);
  expect(staticCheck(new URL('/app/models/unknown.task', context.self.location.origin))).toBe(false);
  expect(staticCheck(new URL('/app/models/hand_landmarker.task?key=secret', context.self.location.origin))).toBe(false);
  expect(staticCheck(new URL('/assets/main-ab12.js', context.self.location.origin))).toBe(false);
  expect(staticCheck(new URL('https://example.com/assets/main.js'))).toBe(false);
  const respondWith = vi.fn();
  events.fetch({ request: { url: 'https://example.com/data', method: 'GET' }, respondWith });
  expect(respondWith).toHaveBeenCalledOnce();
});
