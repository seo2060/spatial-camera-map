// Caches the app files only. Device data (/api/) is never stored on the iPad.
const CACHE = 'rg-2';
const SHELL = ['/', '/app.js', '/style.css', '/manifest.webmanifest', '/icon-180.png'];
self.addEventListener('install', e => e.waitUntil(caches.open(CACHE).then(c => c.addAll(SHELL)).then(() => self.skipWaiting())));
self.addEventListener('activate', e => e.waitUntil(caches.keys()
  .then(ks => Promise.all(ks.filter(k => k !== CACHE).map(k => caches.delete(k)))).then(() => self.clients.claim())));
self.addEventListener('fetch', e => {
  const u = new URL(e.request.url);
  if (e.request.method !== 'GET' || !SHELL.includes(u.pathname)) return;
  // latest files when the server is on, cached files when it is off
  e.respondWith(fetch(e.request).then(r => {
    if (r.ok) { const copy = r.clone(); e.waitUntil(caches.open(CACHE).then(c => c.put(u.pathname, copy))); }
    return r;
  }).catch(() => caches.match(u.pathname)));
});
