// 화면 파일만 저장한다. 기기 정보(/api/)는 iPad 에 절대 저장하지 않는다.
const CACHE = 'rg-1';
const SHELL = ['/', '/app.js', '/style.css', '/manifest.webmanifest', '/icon-180.png'];
self.addEventListener('install', e => e.waitUntil(caches.open(CACHE).then(c => c.addAll(SHELL)).then(() => self.skipWaiting())));
self.addEventListener('activate', e => e.waitUntil(caches.keys()
  .then(ks => Promise.all(ks.filter(k => k !== CACHE).map(k => caches.delete(k)))).then(() => self.clients.claim())));
self.addEventListener('fetch', e => {
  const u = new URL(e.request.url);
  if (e.request.method !== 'GET' || !SHELL.includes(u.pathname)) return;
  // 서버가 켜져 있으면 최신 화면, 꺼져 있으면 저장된 화면
  e.respondWith(fetch(e.request).then(r => {
    if (r.ok) { const copy = r.clone(); e.waitUntil(caches.open(CACHE).then(c => c.put(u.pathname, copy))); }
    return r;
  }).catch(() => caches.match(u.pathname)));
});
