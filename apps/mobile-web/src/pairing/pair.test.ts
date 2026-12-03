import { afterEach, expect, it, vi } from 'vitest';
import { takeInvite } from './pair';
afterEach(() => vi.unstubAllGlobals());
it('removes valid and malformed invitation fragments synchronously', () => {
  const replaceState = vi.fn();
  const location = { hash: '#v=1&r=invalid', href: 'https://example.com/sub/#v=1&r=invalid', pathname: '/sub/', search: '' };
  vi.stubGlobal('location', location); vi.stubGlobal('history', { replaceState });
  expect(takeInvite()).toBe(location.href);
  expect(replaceState).toHaveBeenCalledWith(null, '', '/sub/');
  location.hash = '';
  expect(takeInvite()).toBeUndefined();
});
