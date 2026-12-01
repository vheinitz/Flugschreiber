// Flugschreiber-App: Verbindung (Web Serial oder WebUSB), Live-Anzeige,
// Log-Download, Speicherung auf dem Handy (IndexedDB), Diagramme, CSV-Export.
import { FdrClient, CMD, STATES, flagsText, parseLog, toCSV } from './protocol.js';

const $ = id => document.getElementById(id);
const css = name => getComputedStyle(document.documentElement).getPropertyValue(name).trim();

// ---------------------------------------------------------------- Transport
// Bodenstation bzw. Flugschreiber melden sich als USB-CDC (Espressif 0x303a).
// Chrome am PC nimmt Web Serial. Auf Android immer WebUSB mit selbst
// gesprochenem CDC-ACM: Chrome 158 (Android 13, Redmi Note 11S) hat zwar
// navigator.serial, dessen Auswahl zeigt den ESP32-C3 am OTG aber nicht an
// ("keine kompatiblen Geräte gefunden"), obwohl Android ihn als Host sieht.
const VENDOR = 0x303a;
const IS_ANDROID = /Android/i.test(navigator.userAgent);

async function openWebSerial(onLine) {
  const port = await navigator.serial.requestPort({ filters: [{ usbVendorId: VENDOR }] });
  await port.open({ baudRate: 115200 });
  const writer = port.writable.getWriter();
  const enc = new TextEncoder();
  let closed = false;
  const reader = port.readable.pipeThrough(new TextDecoderStream()).getReader();
  (async () => {
    let rest = '';
    try {
      for (;;) {
        const { value, done } = await reader.read();
        if (done) break;
        rest += value;
        const lines = rest.split('\n');
        rest = lines.pop();
        lines.forEach(onLine);
      }
    } catch (e) { /* getrennt */ }
    if (!closed) transportLost();
  })();
  return {
    kind: 'Web Serial',
    write: s => writer.write(enc.encode(s)),
    async close() { closed = true; try { await reader.cancel(); writer.releaseLock(); await port.close(); } catch {} },
  };
}

async function openWebUsb(onLine) {
  const dev = await navigator.usb.requestDevice({ filters: [{ vendorId: VENDOR }] });
  await dev.open();
  if (!dev.configuration) await dev.selectConfiguration(1);
  let ctrl, data;
  for (const itf of dev.configuration.interfaces) {
    const alt = itf.alternates[0];
    if (alt.interfaceClass === 2) ctrl = itf;          // CDC Control
    if (alt.interfaceClass === 10) data = itf;         // CDC Data
  }
  if (!ctrl || !data) throw new Error('Kein CDC-Interface gefunden');
  await dev.claimInterface(ctrl.interfaceNumber).catch(() => {});
  await dev.claimInterface(data.interfaceNumber);
  const eps = data.alternates[0].endpoints;
  const epIn = eps.find(e => e.direction === 'in').endpointNumber;
  const epOut = eps.find(e => e.direction === 'out').endpointNumber;
  const ci = { requestType: 'class', recipient: 'interface', index: ctrl.interfaceNumber };
  // SET_LINE_CODING 115200 8N1, dann SET_CONTROL_LINE_STATE DTR+RTS gemeinsam
  // (wie pyserial; RTS ohne DTR würde den ESP32-C3 zurücksetzen).
  await dev.controlTransferOut({ ...ci, request: 0x20, value: 0 }, new Uint8Array([0x00, 0xc2, 0x01, 0x00, 0, 0, 8]));
  await dev.controlTransferOut({ ...ci, request: 0x22, value: 0x03 });
  const enc = new TextEncoder(), dec = new TextDecoder();
  let closed = false;
  (async () => {
    let rest = '';
    try {
      while (!closed) {
        const r = await dev.transferIn(epIn, 4096);
        if (r.status !== 'ok' || !r.data) continue;
        rest += dec.decode(r.data, { stream: true });
        const lines = rest.split('\n');
        rest = lines.pop();
        lines.forEach(onLine);
      }
    } catch (e) { /* getrennt */ }
    if (!closed) transportLost();
  })();
  return {
    kind: 'WebUSB',
    write: s => dev.transferOut(epOut, enc.encode(s)),
    async close() { closed = true; try { await dev.close(); } catch {} },
  };
}

// ---------------------------------------------------------------- Speicher (IndexedDB)
const db = await new Promise((res, rej) => {
  const r = indexedDB.open('flugschreiber', 1);
  r.onupgradeneeded = () => r.result.createObjectStore('logs', { keyPath: 'key' });
  r.onsuccess = () => res(r.result);
  r.onerror = () => rej(r.error);
});
const store = mode => db.transaction('logs', mode).objectStore('logs');
const req = r => new Promise((res, rej) => { r.onsuccess = () => res(r.result); r.onerror = () => rej(r.error); });
const dbAll = () => req(store('readonly').getAll());
const dbPut = v => req(store('readwrite').put(v));
const dbGet = k => req(store('readonly').get(k));
const dbDel = k => req(store('readwrite').delete(k));

// ---------------------------------------------------------------- Diagramm
// Liniendiagramm auf Canvas; mehrere Diagramme teilen sich ein Fadenkreuz.
class LineChart {
  constructor(parent, { title, unit, series, group }) {
    Object.assign(this, { title, unit, series, group });
    this.el = document.createElement('div');
    this.el.className = 'chart';
    this.el.innerHTML = `<div class="head"><span class="title">${title}</span><span class="legend">${
      series.map(s => `<span class="${s.dash ? 'dash' : ''}" style="--c:var(${s.color})">${s.label}</span>`).join('')
    }</span></div><canvas></canvas><div class="tip" hidden></div>`;
    parent.appendChild(this.el);
    this.cv = this.el.querySelector('canvas');
    this.tip = this.el.querySelector('.tip');
    this.t = new Float32Array(0); this.cols = {}; this.t0 = 0; this.t1 = 1; this.marker = null; this.hoverT = null;
    group?.push(this);
    new ResizeObserver(() => this.draw()).observe(this.cv);
    const move = e => {
      const r = this.cv.getBoundingClientRect();
      const x = e.clientX - r.left;
      if (x < this.pad.l || x > r.width - this.pad.r) return this.setHoverAll(null);
      this.setHoverAll(this.t0 + (x - this.pad.l) / (r.width - this.pad.l - this.pad.r) * (this.t1 - this.t0));
    };
    this.cv.addEventListener('pointermove', move);
    this.cv.addEventListener('pointerdown', move);
    this.cv.addEventListener('pointerleave', () => this.setHoverAll(null));
    this.pad = { l: 44, r: 40, t: 8, b: 22 };
  }
  setHoverAll(t) { for (const c of this.group || [this]) { c.hoverT = t; c.draw(); } }
  setData(t, cols, marker = null) {
    this.t = t; this.cols = cols; this.marker = marker;
    if (t.length) { this.t0 = t[0]; this.t1 = t[t.length - 1] || 1; }
    this.draw();
  }
  setRange(t0, t1) { this.t0 = t0; this.t1 = Math.max(t1, t0 + 0.1); this.draw(); }

  // Index-Bereich im sichtbaren Zeitfenster (t ist aufsteigend)
  idx(tv) {
    let lo = 0, hi = this.t.length - 1;
    while (lo < hi) { const m = (lo + hi) >> 1; if (this.t[m] < tv) lo = m + 1; else hi = m; }
    return lo;
  }

  draw() {
    const cv = this.cv, dpr = devicePixelRatio || 1;
    const W = cv.clientWidth, H = cv.clientHeight;
    if (!W) return;
    cv.width = W * dpr; cv.height = H * dpr;
    const g = cv.getContext('2d');
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, W, H);
    const { l, r, t: pt, b } = this.pad;
    const pw = W - l - r, ph = H - pt - b;
    const n = this.t.length;
    g.font = '11px system-ui, sans-serif';
    if (!n) {
      g.fillStyle = css('--text-secondary');
      g.fillText('keine Daten', l + 8, pt + 20);
      this.tip.hidden = true;
      return;
    }
    const i0 = Math.max(0, this.idx(this.t0) - 1), i1 = Math.min(n - 1, this.idx(this.t1));
    // y-Bereich über alle Serien im Fenster
    let ymin = Infinity, ymax = -Infinity;
    for (const s of this.series) {
      const c = this.cols[s.key];
      for (let i = i0; i <= i1; i++) { const v = c[i]; if (v < ymin) ymin = v; if (v > ymax) ymax = v; }
    }
    if (ymin === ymax) { ymin -= 1; ymax += 1; }
    const ticks = niceTicks(ymin, ymax, 5);
    ymin = Math.min(ymin, ticks[0]); ymax = Math.max(ymax, ticks[ticks.length - 1]);
    const X = tv => l + (tv - this.t0) / (this.t1 - this.t0) * pw;
    const Y = v => pt + (1 - (v - ymin) / (ymax - ymin)) * ph;

    // Gitter und Achsen, zurückhaltend
    g.strokeStyle = css('--grid'); g.lineWidth = 1; g.fillStyle = css('--text-secondary');
    g.textAlign = 'right'; g.textBaseline = 'middle';
    for (const tv of ticks) {
      const y = Math.round(Y(tv)) + 0.5;
      g.beginPath(); g.moveTo(l, y); g.lineTo(l + pw, y); g.stroke();
      g.fillText(fmt(tv), l - 6, y);
    }
    g.textAlign = 'center'; g.textBaseline = 'top';
    for (const tv of niceTicks(this.t0, this.t1, 6)) {
      if (tv < this.t0 || tv > this.t1) continue;
      g.fillText(fmt(tv) + ' s', X(tv), pt + ph + 6);
    }
    g.save(); g.translate(10, pt + ph / 2); g.rotate(-Math.PI / 2); g.textBaseline = 'top'; g.fillText(this.unit, 0, -4); g.restore();

    // Ereignismarke (Aufprall)
    if (this.marker && this.marker.t >= this.t0 && this.marker.t <= this.t1) {
      const x = Math.round(X(this.marker.t)) + 0.5;
      g.strokeStyle = css('--marker'); g.setLineDash([3, 3]);
      g.beginPath(); g.moveTo(x, pt); g.lineTo(x, pt + ph); g.stroke(); g.setLineDash([]);
      g.fillStyle = css('--text-primary'); g.textAlign = 'left'; g.textBaseline = 'top';
      g.fillText(this.marker.label, x + 4, pt + 2);
    }

    // Linien; bei mehr Punkten als Pixeln Min/Max je Pixelspalte
    g.save(); g.beginPath(); g.rect(l, pt, pw, ph); g.clip();
    g.lineWidth = 2; g.lineJoin = 'round';
    const dense = (i1 - i0) > pw * 2;
    for (const s of this.series) {
      const c = this.cols[s.key];
      g.strokeStyle = css(s.color); g.setLineDash(s.dash ? [5, 4] : []);
      g.beginPath();
      if (dense) {
        let col = -1, mn = 0, mx = 0;
        for (let i = i0; i <= i1; i++) {
          const x = Math.floor(X(this.t[i]));
          if (x !== col) {
            if (col >= 0) { g.lineTo(col, Y(mn)); g.lineTo(col, Y(mx)); }
            col = x; mn = mx = c[i];
            if (i === i0) g.moveTo(x, Y(c[i]));
          } else { if (c[i] < mn) mn = c[i]; if (c[i] > mx) mx = c[i]; }
        }
        g.lineTo(col, Y(mn)); g.lineTo(col, Y(mx));
      } else {
        for (let i = i0; i <= i1; i++) { const x = X(this.t[i]), y = Y(c[i]); i === i0 ? g.moveTo(x, y) : g.lineTo(x, y); }
      }
      g.stroke();
    }
    g.restore(); g.setLineDash([]);

    // Direktbeschriftung am rechten Rand (Text in Textfarbe, nicht Serienfarbe)
    g.textAlign = 'left'; g.textBaseline = 'middle'; g.fillStyle = css('--text-secondary');
    const used = [];
    for (const s of this.series) {
      let y = Y(this.cols[s.key][i1]);
      for (const u of used) if (Math.abs(u - y) < 12) y = u + 12;
      used.push(y);
      g.fillText(s.label, l + pw + 6, Math.min(Math.max(y, pt + 6), pt + ph - 6));
    }

    // Fadenkreuz + Tooltip
    if (this.hoverT == null || this.hoverT < this.t0 || this.hoverT > this.t1) { this.tip.hidden = true; return; }
    const i = Math.min(this.idx(this.hoverT), n - 1);
    const x = Math.round(X(this.t[i])) + 0.5;
    g.strokeStyle = css('--text-secondary'); g.lineWidth = 1;
    g.beginPath(); g.moveTo(x, pt); g.lineTo(x, pt + ph); g.stroke();
    for (const s of this.series) {
      const y = Y(this.cols[s.key][i]);
      g.fillStyle = css('--surface-1'); g.beginPath(); g.arc(x, y, 5, 0, 7); g.fill();
      g.fillStyle = css(s.color); g.beginPath(); g.arc(x, y, 3.5, 0, 7); g.fill();
    }
    this.tip.innerHTML = `<b>t = ${this.t[i].toFixed(2)} s</b><br>` + this.series.map(s =>
      `<i style="--c:var(${s.color})"></i>${s.label}: ${this.cols[s.key][i].toFixed(s.dec ?? 2)} ${this.unit}`).join('<br>');
    this.tip.hidden = false;
    const tw = this.tip.offsetWidth;
    this.tip.style.left = (x + 12 + tw > W ? x - 12 - tw : x + 12) + 'px';
    this.tip.style.top = (this.el.querySelector('.head').offsetHeight + pt + 4) + 'px';
  }
}

function niceTicks(a, b, count) {
  const span = b - a || 1;
  const step0 = span / count, mag = 10 ** Math.floor(Math.log10(step0));
  const step = [1, 2, 2.5, 5, 10].map(m => m * mag).find(s => s >= step0);
  const out = [];
  for (let v = Math.floor(a / step) * step; v <= b + step * 1e-6; v += step) out.push(+v.toFixed(10));
  if (out[out.length - 1] < b) out.push(out[out.length - 1] + step);
  return out;
}
const fmt = v => Math.abs(v) >= 100 ? v.toFixed(0) : +v.toFixed(2) + '';

// |a| aus den Komponenten
function withNorm(cols) {
  const n = cols.ax.length, a = new Float32Array(n);
  for (let i = 0; i < n; i++) a[i] = Math.hypot(cols.ax[i], cols.ay[i], cols.az[i]);
  return { ...cols, an: a };
}
const ACC_SERIES = [
  { key: 'ax', label: 'ax', color: '--series-1' }, { key: 'ay', label: 'ay', color: '--series-2' },
  { key: 'az', label: 'az', color: '--series-3' }, { key: 'an', label: '|a|', color: '--text-secondary', dash: true },
];

// ---------------------------------------------------------------- Künstlicher Horizont
function drawHorizon(roll, pitch) {
  const cv = $('horizon'), g = cv.getContext('2d'), W = cv.width, R = W / 2;
  g.save();
  g.clearRect(0, 0, W, W);
  g.beginPath(); g.arc(R, R, R, 0, 7); g.clip();
  g.translate(R, R);
  // Roll positiv (rechte Fläche unten) -> Horizont dreht gegen den Uhrzeigersinn
  g.rotate(-roll * Math.PI / 180);
  const k = R / 45;                         // 45° Nick = halber Radius
  const y0 = pitch * k;                     // Nase hoch -> Horizont nach unten
  g.fillStyle = '#4a90d9'; g.fillRect(-2 * W, -2 * W + y0, 4 * W, 2 * W);
  g.fillStyle = '#8b5a2b'; g.fillRect(-2 * W, y0, 4 * W, 2 * W);
  g.strokeStyle = '#fff'; g.lineWidth = 2;
  g.beginPath(); g.moveTo(-2 * W, y0); g.lineTo(2 * W, y0); g.stroke();
  g.fillStyle = '#fff'; g.font = `${W / 22}px system-ui`; g.textBaseline = 'middle';
  for (const p of [-30, -20, -10, 10, 20, 30]) {
    const y = y0 - p * k, w = (Math.abs(p) % 20 === 0 ? 0.3 : 0.18) * R;
    g.beginPath(); g.moveTo(-w, y); g.lineTo(w, y); g.lineWidth = 1.5; g.stroke();
    g.fillText(String(p), w + 6, y);
  }
  g.restore();
  // festes Flugzeugsymbol
  g.save(); g.translate(R, R); g.strokeStyle = '#ffd400'; g.lineWidth = W / 60; g.lineCap = 'round';
  g.beginPath(); g.moveTo(-0.55 * R, 0); g.lineTo(-0.18 * R, 0); g.lineTo(-0.09 * R, 0.09 * R); g.lineTo(0, 0);
  g.lineTo(0.09 * R, 0.09 * R); g.lineTo(0.18 * R, 0); g.lineTo(0.55 * R, 0); g.stroke(); g.restore();
}

// ---------------------------------------------------------------- App-Zustand
let transport = null;
let lastHb = null;
let hbTimer = null;
const client = new FdrClient(s => transport?.write(s));
const logBox = $('log');
function logMsg(s) {
  logBox.textContent = (new Date().toLocaleTimeString() + '  ' + s + '\n' + logBox.textContent).slice(0, 4000);
}

client.on('text', logMsg);
client.on('status', logMsg);
client.on('heartbeat', hb => {
  lastHb = hb;
  clearTimeout(hbTimer);
  hbTimer = setTimeout(() => { lastHb = null; updateConn(); }, 3000);
  updateConn();
});

// Live-Puffer: 30 s bei 10 Hz
const LIVE_N = 300;
const live = { t: [], ax: [], ay: [], az: [] };
const liveChart = new LineChart($('liveChart'), { title: 'Beschleunigung, letzte 30 s', unit: 'g', series: ACC_SERIES });
let liveDirty = false;
client.on('live', s => {
  for (const k of ['t', 'ax', 'ay', 'az']) { live[k].push(s[k]); if (live[k].length > LIVE_N) live[k].shift(); }
  $('vRoll').textContent = s.roll.toFixed(1) + '°';
  $('vPitch').textContent = s.pitch.toFixed(1) + '°';
  $('vAcc').textContent = Math.hypot(s.ax, s.ay, s.az).toFixed(2) + ' g';
  drawHorizon(s.roll, s.pitch);
  liveDirty = true;
});
setInterval(() => {
  if (!liveDirty || $('tab-live').hidden) return;
  liveDirty = false;
  const t = Float32Array.from(live.t), cols = withNorm({
    ax: Float32Array.from(live.ax), ay: Float32Array.from(live.ay), az: Float32Array.from(live.az) });
  liveChart.setData(t, cols);
}, 200);

function updateConn() {
  const on = !!transport, hb = lastHb;
  $('btnConnect').textContent = on ? 'Trennen' : 'Verbinden';
  $('connDot').className = 'dot' + (hb ? (hb.state === 1 ? ' armed' : ' on') : '');
  $('connText').textContent = !on ? 'getrennt' : !hb ? `${transport.kind} – warte auf Flugschreiber` :
    `${STATES[hb.state]}${hb.impact ? ' · Aufprall' : ''}`;
  $('vState').textContent = hb ? STATES[hb.state] : '–';
  const ready = !!hb, disarmed = ready && hb.state === 0;
  $('btnArm').disabled = !ready;
  $('btnArm').textContent = hb?.state === 1 ? 'Aufzeichnung beenden' : 'Aufzeichnung starten';
  for (const id of ['btnLevel', 'btnClearCal', 'btnList', 'btnLoadAll', 'btnEraseAll']) $(id).disabled = !disarmed;
  $('devInfo').textContent = hb ? `${hb.logCount} Logs am Schreiber · ${(hb.freeBytes / 1024).toFixed(0)} kB frei · ` +
    `Einbaulage ${hb.calibrated ? 'kalibriert' : 'nicht kalibriert'} · Schreiber ${hb.mac}` : '';
}

function transportLost() { transport = null; lastHb = null; logMsg('Verbindung verloren'); updateConn(); }

$('btnConnect').onclick = async () => {
  if (transport) { const t = transport; transport = null; await t.close(); lastHb = null; updateConn(); return; }
  try {
    const onLine = l => client.handleLine(l);
    if ('usb' in navigator && (IS_ANDROID || !('serial' in navigator))) transport = await openWebUsb(onLine);
    else if ('serial' in navigator) transport = await openWebSerial(onLine);
    else throw new Error('Dieser Browser kann kein USB (Chrome verwenden)');
    logMsg(`verbunden über ${transport.kind}`);
  } catch (e) { if (e.name !== 'NotFoundError') logMsg('Fehler: ' + e.message); transport = null; }
  updateConn();
};

$('btnArm').onclick = () => client.command(lastHb?.state === 1 ? CMD.DISARM : CMD.ARM);
$('btnLevel').onclick = () => client.command(CMD.LEVEL_CAL);
$('btnClearCal').onclick = () => client.command(CMD.CLEAR_CAL);

// ---------------------------------------------------------------- Tabs
function showTab(name) {
  for (const s of document.querySelectorAll('main > section')) s.hidden = s.id !== 'tab-' + name;
  for (const b of document.querySelectorAll('nav button')) b.classList.toggle('active', b.dataset.tab === name);
  if (name === 'phone') renderPhoneList();
  if (name === 'live') liveDirty = true;
}
for (const b of document.querySelectorAll('nav button')) b.onclick = () => showTab(b.dataset.tab);

// ---------------------------------------------------------------- Logs am Schreiber
let devLogs = [];
const keyOf = (mac, num) => `${mac}_${String(num).padStart(5, '0')}`;

async function refreshDevList() {
  try { devLogs = await client.listLogs(); } catch (e) { logMsg(e.message); return; }
  const mac = client.mac;
  const list = $('devList');
  list.innerHTML = devLogs.length ? '' : '<p class="muted">Keine Logs am Schreiber.</p>';
  for (const e of devLogs) {
    const local = await dbGet(keyOf(mac, e.num));
    const div = document.createElement('div');
    div.className = 'item';
    div.innerHTML = `<div class="main"><b>Log ${e.num}</b> ${local ? '· auf dem Handy' : ''}
      <div class="sub">${e.duration_s.toFixed(1)} s · max ${e.max_g.toFixed(1)} g · ${(e.size / 1024).toFixed(0)} kB · ${flagsText(e.flags)}</div></div>`;
    const bl = document.createElement('button'); bl.textContent = local ? 'Neu laden' : 'Laden';
    bl.onclick = () => downloadLogs([e]);
    const bd = document.createElement('button'); bd.textContent = 'Löschen';
    bd.onclick = async () => {
      if (!local && !confirmInline(bd, 'Nicht geladen – sicher?')) return;
      logMsg(await client.erase(e.num)); refreshDevList();
    };
    div.append(bl, bd);
    list.appendChild(div);
  }
}
// Zweimal tippen statt confirm()-Dialog
function confirmInline(btn, text = 'Sicher?') {
  if (btn.dataset.armed) return true;
  btn.dataset.armed = '1'; const old = btn.textContent; btn.textContent = text;
  setTimeout(() => { delete btn.dataset.armed; btn.textContent = old; }, 3000);
  return false;
}

async function downloadLogs(entries) {
  const prog = $('dlProgress');
  prog.hidden = false;
  const mac = client.mac;
  for (const e of entries) {
    try {
      const t0 = performance.now();
      const buf = await client.download(e.num, e.size, f => { prog.value = f; });
      const log = parseLog(buf);
      await dbPut({ key: keyOf(mac, e.num), mac, num: e.num, loadedAt: Date.now(), header: log.header, data: buf });
      logMsg(`Log ${e.num} geladen (${(e.size / 1024).toFixed(0)} kB in ${((performance.now() - t0) / 1000).toFixed(1)} s)`);
    } catch (err) { logMsg(err.message); }
  }
  prog.hidden = true;
  refreshDevList();
}

$('btnList').onclick = refreshDevList;
$('btnLoadAll').onclick = async () => {
  if (!devLogs.length) await refreshDevList();
  const mac = client.mac, todo = [];
  for (const e of devLogs) if (!await dbGet(keyOf(mac, e.num))) todo.push(e);
  if (!todo.length) logMsg('alle Logs sind schon auf dem Handy');
  downloadLogs(todo);
};
$('btnEraseAll').onclick = async () => {
  const b = $('btnEraseAll');
  if (!confirmInline(b)) return;
  logMsg(await client.erase(0xffff)); refreshDevList();
};

// ---------------------------------------------------------------- Logs auf dem Handy
async function renderPhoneList() {
  const all = (await dbAll()).sort((a, b) => b.loadedAt - a.loadedAt);
  const list = $('phoneList');
  list.innerHTML = all.length ? '' : '<p class="muted">Noch keine Logs geladen. Verbinden → „Am Schreiber“ → Laden.</p>';
  for (const r of all) {
    const h = r.header;
    const div = document.createElement('div');
    div.className = 'item';
    div.innerHTML = `<div class="main"><b>Log ${r.num}</b>
      <div class="sub">${h.duration_s.toFixed(1)} s · max ${h.max_g.toFixed(1)} g · ${flagsText(h.flags)} · geladen ${new Date(r.loadedAt).toLocaleString()}</div></div>`;
    const b = document.createElement('button'); b.textContent = 'Ansehen'; b.className = 'primary';
    b.onclick = () => openDetail(r.key);
    div.appendChild(b);
    list.appendChild(div);
  }
}

// ---------------------------------------------------------------- Detailansicht
let cur = null;
const detailGroup = [];
const detailCharts = [
  new LineChart($('detailCharts'), { title: 'Beschleunigung', unit: 'g', series: ACC_SERIES, group: detailGroup }),
  new LineChart($('detailCharts'), { title: 'Lagewinkel', unit: '°', group: detailGroup, series: [
    { key: 'roll', label: 'Roll φ', color: '--series-1', dec: 1 }, { key: 'pitch', label: 'Nick θ', color: '--series-2', dec: 1 }] }),
  new LineChart($('detailCharts'), { title: 'Drehraten', unit: '°/s', group: detailGroup, series: [
    { key: 'p', label: 'p', color: '--series-1', dec: 1 }, { key: 'q', label: 'q', color: '--series-2', dec: 1 },
    { key: 'r', label: 'r', color: '--series-3', dec: 1 }] }),
];

async function openDetail(key) {
  const rec = await dbGet(key);
  const log = parseLog(rec.data);
  cur = { rec, log };
  const h = log.header;
  const stat = (k, v) => `<div class="stat"><div class="k">${k}</div><div class="v">${v}</div></div>`;
  $('detailStats').innerHTML = stat('Log', rec.num) + stat('Dauer', h.duration_s.toFixed(1) + ' s') +
    stat('max |a|', h.max_g.toFixed(1) + ' g') + stat('Aufprall', h.impact_s ? h.impact_s.toFixed(1) + ' s' : '–') +
    stat('Punkte', `${log.n} @ ${h.rate_hz} Hz`) + stat('Ende', flagsText(h.flags));
  showTab('detail');
  const cols = withNorm(log.cols);
  const marker = h.impact_s ? { t: h.impact_s, label: 'Aufprall' } : null;
  for (const c of detailCharts) c.setData(log.cols.t, cols, marker);
  $('rFrom').value = 0; $('rTo').value = 1000;
}

function applyRange() {
  if (!cur) return;
  const t = cur.log.cols.t, T = t[t.length - 1] || 1;
  let a = +$('rFrom').value, b = +$('rTo').value;
  if (a > b - 5) { a = Math.max(0, b - 5); $('rFrom').value = a; }
  for (const c of detailCharts) c.setRange(a / 1000 * T, b / 1000 * T);
}
$('rFrom').oninput = applyRange;
$('rTo').oninput = applyRange;
$('btnBack').onclick = () => showTab('phone');

function csvFile() {
  const name = `flugschreiber_log${String(cur.rec.num).padStart(5, '0')}.csv`;
  return new File([toCSV(cur.log)], name, { type: 'text/csv' });
}
function saveFile(file) {
  const a = document.createElement('a');
  a.href = URL.createObjectURL(file); a.download = file.name; a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 5000);
}
$('btnCsv').onclick = () => saveFile(csvFile());
$('btnShare').onclick = async () => {
  const file = csvFile();
  if (navigator.canShare?.({ files: [file] })) {
    try { await navigator.share({ files: [file], title: file.name }); } catch (e) { if (e.name !== 'AbortError') logMsg(e.message); }
  } else saveFile(file);   // Desktop ohne Teilen-Funktion
};
$('btnDelLocal').onclick = async () => {
  if (!confirmInline($('btnDelLocal'))) return;
  await dbDel(cur.rec.key); cur = null; showTab('phone');
};

// ---------------------------------------------------------------- Start
drawHorizon(0, 0);
updateConn();
if ('serviceWorker' in navigator) navigator.serviceWorker.register('sw.js').catch(() => {});
