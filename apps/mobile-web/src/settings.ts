const HANDS_KEY = 'tc-mocap-hands-enabled';

/** Unavailable storage leaves the explicit opt-in off. */
export function readHandsEnabled(): boolean {
  try { return localStorage.getItem(HANDS_KEY) === 'true'; } catch { return false; }
}

/** Save only the control, never any detected points. */
export function saveHandsEnabled(enabled: boolean): void {
  try { localStorage.setItem(HANDS_KEY, String(enabled)); } catch { /* Session control still works. */ }
}
