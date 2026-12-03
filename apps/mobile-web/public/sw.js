// Only site-owned static assets are cached, never observations, keys or invites.
const CACHE = 'tc-mocap-static-v1';
const SHELL = ['./', './manifest.webmanifest', './icon.svg'];
const BASE = new URL('./', self.location.href);
function isStatic(url) {
  if (url.origin !== BASE.origin || url.search || !url.pathname.startsWith(BASE.pathname)) return false;
  const relative = url.pathname.slice(BASE.pathname.length);
  return SHELL.some(path => new URL(path, BASE).pathname === url.pathname) ||
    /^(assets|wasm)\/[a-zA-Z0-9_.-]+$/.test(relative) ||
    /^models\/(pose_landmarker_lite|hand_landmarker)\.task$/.test(relative) || relative === 'charuco.wasm';
}
self.addEventListener('install', event => {
  event.waitUntil(caches.open(CACHE).then(cache => Promise.all(SHELL.map(async path => {
    const request = new Request(new URL(path, BASE), { redirect: 'error', cache: 'no-store' });
    const response = await fetch(request);
    if (!response.ok) throw new Error('Static asset unavailable');
    await cache.put(request, response);
  }))));
});
self.addEventListener('activate', event => {
  event.waitUntil(caches.keys().then(keys => Promise.all(keys.filter(key => key.startsWith('tc-mocap-static-') && key !== CACHE).map(key => caches.delete(key)))));
});
self.addEventListener('fetch', event => {
  const url = new URL(event.request.url);
  // The relay-list fetch is signaling metadata and must bypass the static cache.
  if (url.href === 'https://data.tik-choco.com/server/relays.json') return;
  if (url.origin !== BASE.origin) { event.respondWith(Promise.resolve(Response.error())); return; }
  if (event.request.method !== 'GET' || !isStatic(url)) return;
  event.respondWith(caches.open(CACHE).then(async cache => {
    const cached = await cache.match(event.request);
    if (cached) return cached;
    const response = await fetch(event.request, { redirect: 'error' });
    if (response.ok && !response.headers.get('cache-control')?.includes('no-store')) await cache.put(event.request, response.clone());
    return response;
  }));
});
