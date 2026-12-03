/** Remove invitation credentials synchronously, before storage, workers or I/O. */
export function takeInvite(): string | undefined {
  if (!location.hash) return undefined;
  const value = location.href;
  history.replaceState(null, '', location.pathname + location.search);
  return value;
}
