// Bar Path offline cache. Bump VERSION when files change (the build does it automatically).
const VERSION = 'bp-0ea35c6d';
const FILES = ["./", "index.html", "core.js", "coach.js", "manifest.webmanifest", "icons/icon-192.png", "icons/icon-512.png", "icons/apple-touch-icon.png", "mp/pose.js", "mp/pose_solution_packed_assets_loader.js", "mp/pose_solution_simd_wasm_bin.js", "mp/pose_solution_simd_wasm_bin.wasm", "mp/pose_solution_wasm_bin.js", "mp/pose_solution_wasm_bin.wasm", "mp/pose_web.binarypb", "mp/pose_solution_packed_assets.data", "mp/pose_landmark_full.tflite"];
self.addEventListener('install', e => { e.waitUntil(caches.open(VERSION).then(c => c.addAll(FILES))); self.skipWaiting(); });
self.addEventListener('activate', e => { e.waitUntil(caches.keys().then(ks => Promise.all(ks.filter(k => k !== VERSION).map(k => caches.delete(k)))).then(() => self.clients.claim())); });
self.addEventListener('fetch', e => {
  const req = e.request; if (req.method !== 'GET') return;
  const url = new URL(req.url);
  if (url.protocol === 'blob:' || req.headers.has('range')) return;
  // fonts: use the network when there is one, keep a copy for offline
  if (url.host.endsWith('googleapis.com') || url.host.endsWith('gstatic.com')) {
    e.respondWith(caches.open(VERSION + '-fonts').then(c => fetch(req).then(r => { c.put(req, r.clone()); return r; }).catch(() => c.match(req))));
    return;
  }
  if (url.origin !== location.origin) return;
  e.respondWith(caches.match(req, {ignoreSearch: true}).then(hit => hit || fetch(req).then(r => {
    // big optional files (the precise body model) are kept for offline use after their first download
    if (r.ok && /\.tflite$/.test(url.pathname)) { const c = r.clone(); caches.open(VERSION).then(ca => ca.put(req, c)); }
    return r;
  })));
});
