/** Reject external destinations before handing a request to the browser. */
export function localUrl(input: string | URL, origin = location.origin): URL {
  const url = new URL(input, origin);
  if (url.origin !== origin || !['https:', 'http:'].includes(url.protocol) || url.username || url.password) {
    throw new Error('外部への通信を遮断しました。');
  }
  return url;
}

/** Install before importing the inference SDK, in both window and worker. */
export function installNetworkGuard(allowSignaling = false): void {
  const originalFetch = globalThis.fetch.bind(globalThis);
  globalThis.fetch = (input, init) => {
    try {
      const value = input instanceof Request ? input.url : input;
      const signaling = allowSignaling && String(value) === 'https://data.tik-choco.com/server/relays.json';
      if (signaling) {
        const method = init?.method ?? (input instanceof Request ? input.method : 'GET');
        if (method.toUpperCase() !== 'GET' || init?.body || (input instanceof Request && input.body)) throw new Error('シグナリング一覧取得以外の通信を遮断しました。');
        return originalFetch(input, { ...init, credentials: 'omit', redirect: 'error' });
      }
      localUrl(value);
      return originalFetch(input, { ...init, redirect: 'error' });
    } catch (error) { return Promise.reject(error); }
  };
  if (typeof XMLHttpRequest !== 'undefined') {
    const open = XMLHttpRequest.prototype.open;
    XMLHttpRequest.prototype.open = function (method: string, url: string | URL, async: boolean = true, username?: string | null, password?: string | null) {
      localUrl(url);
      open.call(this, method, url, async, username, password);
    };
  }
  if ('sendBeacon' in navigator) {
    navigator.sendBeacon = () => false; // No analytics or asynchronous uploads.
  }
}

/** Resolve assets from the page directory even inside a hashed worker bundle. */
let workerAssetBase: string | undefined;
export function setAssetBase(base: string): void { workerAssetBase = localUrl(base).href; }
export function assetUrl(path: string): URL {
  const base = typeof document !== 'undefined' ? document.baseURI : workerAssetBase ?? new URL('../', location.href).href;
  return localUrl(new URL(path, base));
}

/** Same-origin JSON with bounded responses and no storage or redirects. */
export async function localJson(path: string, init?: RequestInit): Promise<unknown> {
  const response = await fetch(localUrl(path), { ...init, cache: 'no-store', credentials: 'same-origin', redirect: 'error' });
  if (!response.ok) throw new Error('PCへの要求に失敗しました。');
  if (Number(response.headers.get('content-length') ?? 0) > 8192) throw new Error('応答が上限を超えました。');
  const reader = response.body?.getReader();
  if (!reader) throw new Error('PCから応答がありません。');
  const chunks: Uint8Array[] = [];
  let length = 0;
  try {
    for (;;) {
      const { done, value } = await reader.read();
      if (done) break;
      length += value.byteLength;
      if (length > 8192) throw new Error('応答が上限を超えました。');
      chunks.push(value);
    }
  } finally { await reader.cancel(); }
  const bytes = new Uint8Array(length);
  let offset = 0;
  for (const chunk of chunks) { bytes.set(chunk, offset); offset += chunk.length; }
  return JSON.parse(new TextDecoder().decode(bytes)) as unknown;
}

/** Narrow untrusted JSON objects without accepting arrays or null. */
export function record(value: unknown): Record<string, unknown> {
  if (!value || typeof value !== 'object' || Array.isArray(value)) throw new Error('PCからの応答が不正です。');
  return value as Record<string, unknown>;
}

/** Preserve u64 identifiers as decimal strings. */
export function u64String(value: unknown): string {
  if (typeof value !== 'string' || !/^(0|[1-9]\d{0,19})$/.test(value) || BigInt(value) > 0xffffffffffffffffn) {
    throw new Error('識別子が不正です。');
  }
  return value;
}
