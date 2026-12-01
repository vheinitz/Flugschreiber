// Protokoll des Flugdatenschreibers (Gegenstück zu flugschreiber/flugschreiber.ino
// und fdr.py). Ohne DOM-Bezug, damit es auch unter Node testbar ist.
//
// Zeilen von der Gegenstelle: "RX <mac> <hex>" (Frame) oder "# Text".
// Zeilen zur Gegenstelle:     "TX <hex>".
// Achsen nach DIN 9300: x vorn, y rechts, z unten.

export const MSG = {
  HEARTBEAT: 0x01, LIVE: 0x02,
  LOG_REQUEST_LIST: 0x10, LOG_ENTRY: 0x11,
  LOG_REQUEST_DATA: 0x12, LOG_DATA: 0x13, LOG_ERASE: 0x14,
  COMMAND: 0x20, STATUSTEXT: 0x30,
};
export const CMD = { LEVEL_CAL: 1, CLEAR_CAL: 2, ARM: 3, DISARM: 4 };
export const STATES = { 0: 'DISARMED', 1: 'ARMED' };
export const FLAGS = { 1: 'Landung erkannt', 2: 'manuell beendet', 4: 'Flash voll', 8: 'Aufprall' };
export const CSV_HEADER = 't_s,ax_g,ay_g,az_g,p_dps,q_dps,r_dps,roll_deg,pitch_deg';
const LOG_DATA_MAX = 232;
const SAMPLE_SIZE = 20;
const HEADER_SIZE = 32;

export const flagsText = f => Object.entries(FLAGS).filter(([b]) => f & b).map(([, t]) => t).join(', ') || '-';

const toHex = b => Array.from(b, x => x.toString(16).padStart(2, '0')).join('');
function fromHex(s) {
  const out = new Uint8Array(s.length >> 1);
  for (let i = 0; i < out.length; i++) out[i] = parseInt(s.substr(2 * i, 2), 16);
  return out;
}

// Ein Sample (20 Byte) in SI-Einheiten: s, g, °/s, °.
export function parseSample(dv, o) {
  return {
    t: dv.getUint32(o, true) / 1000,
    ax: dv.getInt16(o + 4, true) / 1000, ay: dv.getInt16(o + 6, true) / 1000, az: dv.getInt16(o + 8, true) / 1000,
    p: dv.getInt16(o + 10, true) / 10, q: dv.getInt16(o + 12, true) / 10, r: dv.getInt16(o + 14, true) / 10,
    roll: dv.getInt16(o + 16, true) / 100, pitch: dv.getInt16(o + 18, true) / 100,
  };
}

// Log-Datei -> { header, cols: {t, ax, ..., pitch} als Float32Array }
export const COLS = ['t', 'ax', 'ay', 'az', 'p', 'q', 'r', 'roll', 'pitch'];
export function parseLog(buf) {
  const dv = new DataView(buf instanceof ArrayBuffer ? buf : buf.buffer, buf.byteOffset || 0, buf.byteLength);
  const magic = String.fromCharCode(dv.getUint8(0), dv.getUint8(1), dv.getUint8(2), dv.getUint8(3));
  if (magic !== 'FDR1') throw new Error('keine FDR-Datei');
  const header = {
    version: dv.getUint16(4, true), rate_hz: dv.getUint16(6, true), sample_size: dv.getUint16(8, true),
    flags: dv.getUint16(10, true), log_num: dv.getUint32(12, true), sample_count: dv.getUint32(16, true),
    impact_s: dv.getUint32(20, true) / 1000, duration_s: dv.getUint32(24, true) / 1000,
    max_g: dv.getUint16(28, true) / 1000,
  };
  const ss = header.sample_size || SAMPLE_SIZE;
  const n = Math.floor((dv.byteLength - HEADER_SIZE) / ss);
  const cols = Object.fromEntries(COLS.map(c => [c, new Float32Array(n)]));
  for (let i = 0; i < n; i++) {
    const s = parseSample(dv, HEADER_SIZE + i * ss);
    for (const c of COLS) cols[c][i] = s[c];
  }
  return { header, cols, n };
}

export function toCSV(log) {
  const { cols, n } = log;
  const dec = [3, 3, 3, 3, 1, 1, 1, 2, 2];
  const lines = [CSV_HEADER];
  for (let i = 0; i < n; i++) lines.push(COLS.map((c, k) => cols[c][i].toFixed(dec[k])).join(','));
  return lines.join('\n') + '\n';
}

// Client: verarbeitet eingehende Zeilen, bietet die Anfragen als Promises an.
export class FdrClient {
  constructor(writeLine) {
    this.writeLine = writeLine;
    this.listeners = new Set();   // (mac, bytes) bei jedem Frame
    this.handlers = {};           // heartbeat, live, status, text
    this.mac = null;
  }
  on(ev, cb) { this.handlers[ev] = cb; }
  emit(ev, ...a) { this.handlers[ev]?.(...a); }

  handleLine(line) {
    line = line.trim();
    if (line.startsWith('#')) { this.emit('text', line.slice(1).trim()); return; }
    const parts = line.split(' ');
    if (parts.length !== 3 || parts[0] !== 'RX') return;
    const d = fromHex(parts[2]);
    if (!d.length) return;
    const dv = new DataView(d.buffer);
    this.mac = parts[1];
    switch (d[0]) {
      case MSG.HEARTBEAT:
        if (d.length >= 14) this.emit('heartbeat', {
          state: d[1], impact: !!d[2], calibrated: !!d[3], logCount: dv.getUint16(4, true),
          freeBytes: dv.getUint32(6, true), uptime_s: dv.getUint32(10, true) / 1000, mac: parts[1],
        });
        break;
      case MSG.LIVE:
        if (d.length >= 2 + SAMPLE_SIZE) this.emit('live', { state: d[1], ...parseSample(dv, 2) });
        break;
      case MSG.STATUSTEXT:
        this.emit('status', new TextDecoder().decode(d.subarray(1)));
        break;
    }
    for (const l of this.listeners) l(parts[1], d, dv);
  }

  send(bytes) { return this.writeLine('TX ' + toHex(bytes) + '\n'); }

  // Sammelt Frames, bis done() true liefert oder idleMs lang nichts Passendes kam.
  collect(match, idleMs, done = () => false) {
    return new Promise(resolve => {
      let timer;
      const finish = () => { this.listeners.delete(l); clearTimeout(timer); resolve(); };
      const arm = () => { clearTimeout(timer); timer = setTimeout(finish, idleMs); };
      const l = (mac, d, dv) => { if (match(d, dv)) { arm(); if (done()) finish(); } };
      this.listeners.add(l);
      arm();
    });
  }

  async listLogs() {
    const entries = new Map();
    let count = null;
    const p = this.collect((d, dv) => {
      if (d[0] !== MSG.LOG_ENTRY || d.length < 19) return false;
      count = dv.getUint16(5, true);
      if (count) entries.set(dv.getUint16(1, true), {
        num: dv.getUint16(1, true), size: dv.getUint32(7, true), duration_s: dv.getUint32(11, true) / 1000,
        max_g: dv.getUint16(15, true) / 1000, flags: dv.getUint16(17, true),
      });
      return true;
    }, 1000, () => count !== null && entries.size === count);
    await this.send([MSG.LOG_REQUEST_LIST]);
    await p;
    if (count === null) throw new Error('keine Antwort vom Flugschreiber');
    return [...entries.values()].sort((a, b) => a.num - b.num);
  }

  // Lädt ein Log. Bereiche am Stück anfordern, Lücken neu anfordern (MAVLink-Prinzip).
  async download(num, size, onProgress) {
    const data = new Uint8Array(size);
    const nChunks = Math.ceil(size / LOG_DATA_MAX);
    const have = new Uint8Array(nChunks);
    let got = 0;
    for (let attempt = 0; attempt < 20 && got < nChunks; attempt++) {
      // zusammenhängende Lücken bestimmen
      const runs = [];
      for (let i = 0; i < nChunks; i++) {
        if (have[i]) continue;
        if (runs.length && runs[runs.length - 1][1] === i - 1) runs[runs.length - 1][1] = i;
        else runs.push([i, i]);
      }
      for (const [s, e] of runs) {
        const p = this.collect((d, dv) => {
          if (d[0] !== MSG.LOG_DATA || dv.getUint16(1, true) !== num) return false;
          const o = dv.getUint32(3, true), c = d[7];
          if (!c) return true;
          const k = Math.floor(o / LOG_DATA_MAX);
          if (!have[k]) { data.set(d.subarray(8, 8 + c), o); have[k] = 1; got++; onProgress?.(got / nChunks); }
          return true;
        }, 600, () => { for (let i = s; i <= e; i++) if (!have[i]) return false; return true; });
        const req = new Uint8Array(11), dv = new DataView(req.buffer);
        req[0] = MSG.LOG_REQUEST_DATA;
        dv.setUint16(1, num, true);
        dv.setUint32(3, s * LOG_DATA_MAX, true);
        dv.setUint32(7, (e - s + 1) * LOG_DATA_MAX, true);
        await this.send(req);
        await p;
      }
    }
    if (got < nChunks) throw new Error(`Log ${num}: ${nChunks - got} Blöcke fehlen`);
    return data.buffer;
  }

  // Wartet auf die Statusmeldung, die der Schreiber als Antwort schickt.
  async request(bytes, timeoutMs = 1500) {
    let text = null;
    const p = this.collect(d => {
      if (d[0] !== MSG.STATUSTEXT) return false;
      text = new TextDecoder().decode(d.subarray(1));
      return true;
    }, timeoutMs, () => text !== null);
    await this.send(bytes);
    await p;
    return text;
  }
  command(cmd) { return this.request([MSG.COMMAND, cmd], cmd === CMD.LEVEL_CAL ? 3000 : 1500); }
  erase(num) { return this.request([MSG.LOG_ERASE, num & 0xff, num >> 8]); }  // 0xFFFF = alle
}
