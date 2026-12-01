// Offline-Cache: auf dem Flugfeld gibt es oft kein Netz.
// Nur eigene Caches aufräumen: auf localhost teilen sich mehrere Apps einen Origin.
// CACHE bei jeder Änderung der App hochzählen, sonst bleibt die alte Version.
const CACHE = 'flugschreiber-v1';
const FILES = ['./', 'index.html', 'app.js', 'protocol.js', 'manifest.webmanifest', 'icon-192.png', 'icon-512.png'];
self.addEventListener('install', e => e.waitUntil(caches.open(CACHE).then(c => c.addAll(FILES)).then(() => self.skipWaiting())));
self.addEventListener('activate', e => e.waitUntil(
  caches.keys().then(ks => Promise.all(ks.filter(k => k.startsWith('flugschreiber-') && k !== CACHE).map(k => caches.delete(k)))).then(() => self.clients.claim())));
self.addEventListener('fetch', e => e.respondWith(caches.match(e.request).then(r => r || fetch(e.request))));
