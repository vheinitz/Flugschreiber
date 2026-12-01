#!/usr/bin/env python3
"""Flugdatenschreiber: Protokoll und Kommandozeilenwerkzeug für den PC.

Spricht mit dem Flugschreiber direkt per USB oder über die Bodenstation
(gleiche Zeilen: "RX <mac> <hex>" rein, "TX <hex>" raus). Das Protokoll ist
in flugschreiber/flugschreiber.ino definiert; app/app.js implementiert es
ein zweites Mal für das Handy.

    python3 fdr.py list
    python3 fdr.py download 3            # -> fdr_log00003.csv
    python3 fdr.py download all
    python3 fdr.py erase 3 | erase all
    python3 fdr.py arm | disarm | level | clear
    python3 fdr.py monitor               # Heartbeat/Live/Meldungen anzeigen
"""
import argparse
import struct
import sys
import time

import serial

MSG_HEARTBEAT, MSG_LIVE = 0x01, 0x02
MSG_LOG_REQUEST_LIST, MSG_LOG_ENTRY = 0x10, 0x11
MSG_LOG_REQUEST_DATA, MSG_LOG_DATA, MSG_LOG_ERASE = 0x12, 0x13, 0x14
MSG_COMMAND, MSG_STATUSTEXT = 0x20, 0x30
CMD = {"level": 1, "clear": 2, "arm": 3, "disarm": 4}

SAMPLE = struct.Struct("<I8h")           # t_ms, ax ay az [mg], p q r [0,1°/s], roll pitch [0,01°]
HEADER = struct.Struct("<4sHHHHIIIIHH")  # siehe LogHeader
HEARTBEAT = struct.Struct("<BBBBHII")
LOG_ENTRY = struct.Struct("<BHHHIIHH")
LOG_DATA_HDR = struct.Struct("<BHIB")
STATES = {0: "DISARMED", 1: "ARMED"}
FLAGS = {1: "Landung erkannt", 2: "manuell beendet", 4: "Flash voll", 8: "Aufprall"}
CSV_HEADER = "t_s,ax_g,ay_g,az_g,p_dps,q_dps,r_dps,roll_deg,pitch_deg"


def sample_to_si(vals):
    """Rohwerte eines Sample -> (t_s, ax, ay, az [g], p, q, r [°/s], roll, pitch [°])."""
    t, ax, ay, az, p, q, r, roll, pitch = vals
    return (t / 1000, ax / 1000, ay / 1000, az / 1000, p / 10, q / 10, r / 10, roll / 100, pitch / 100)


def flags_text(f):
    return ", ".join(t for b, t in FLAGS.items() if f & b) or "-"


class Link:
    """Zeilenbasierte Verbindung zu Flugschreiber oder Bodenstation."""

    def __init__(self, port):
        self.ser = serial.Serial(port, 115200, timeout=0.05)
        # Direkt nach dem Öffnen nimmt der ESP32-C3 (USB-Serial/JTAG) noch nichts
        # an; ohne Pause kamen Befehle erst beim nächsten Öffnen des Ports an.
        time.sleep(0.3)
        self.ser.reset_input_buffer()
        self.rest = b""

    def send(self, data: bytes):
        self.ser.write(b"TX " + data.hex().encode() + b"\n")

    def frames(self, timeout, match=None):
        """Liefert (mac, bytes) bzw. (None, Textzeile), bis timeout lang kein
        passender Frame kam. Ohne match zählt jeder Frame. Live-Daten (10 Hz)
        dürfen die Frist nicht verlängern, sonst endet das Warten nie."""
        end = time.time() + timeout
        while time.time() < end:
            chunk = self.ser.read(4096)
            if not chunk:
                continue
            self.rest += chunk
            *lines, self.rest = self.rest.split(b"\n")
            for raw in lines:
                line = raw.decode(errors="replace").strip()
                if line.startswith("RX "):
                    parts = line.split(" ")
                    if len(parts) == 3:
                        try:
                            d = bytes.fromhex(parts[2])
                        except ValueError:
                            continue
                        if not d:
                            continue
                        if match is None or match(d):
                            end = time.time() + timeout
                        yield parts[1], d
                elif line.startswith("#"):
                    yield None, line


def decode(d: bytes):
    """Frame -> lesbarer Text (für monitor)."""
    m = d[0]
    if m == MSG_HEARTBEAT and len(d) >= HEARTBEAT.size:
        _, st, imp, cal, n, free, up = HEARTBEAT.unpack_from(d)
        return (f"HEARTBEAT {STATES.get(st, st)}{' Aufprall' if imp else ''} "
                f"Einbaulage={'ja' if cal else 'nein'} Logs={n} frei={free // 1024} kB up={up / 1000:.0f} s")
    if m == MSG_LIVE and len(d) >= 2 + SAMPLE.size:
        t, ax, ay, az, p, q, r, roll, pitch = sample_to_si(SAMPLE.unpack_from(d, 2))
        return f"LIVE a=({ax:+.2f},{ay:+.2f},{az:+.2f}) g  roll={roll:+.1f}°  pitch={pitch:+.1f}°"
    if m == MSG_STATUSTEXT:
        return "STATUSTEXT " + d[1:].decode(errors="replace")
    return f"msg 0x{m:02x} ({len(d)} B)"


def list_logs(link):
    link.send(bytes([MSG_LOG_REQUEST_LIST]))
    entries, count = {}, None
    for mac, d in link.frames(1.0, lambda d: d[0] == MSG_LOG_ENTRY):
        if mac and d[0] == MSG_LOG_ENTRY:
            _, num, idx, cnt, size, dur, maxg, flags = LOG_ENTRY.unpack_from(d)
            count = cnt
            if cnt:
                entries[num] = dict(num=num, size=size, duration_ms=dur, max_g=maxg / 1000, flags=flags)
            if len(entries) == count:
                break
    return [entries[k] for k in sorted(entries)]


def download(link, num, size, progress=True):
    """Lädt eine Log-Datei; fehlende Bereiche werden neu angefordert (MAVLink-Prinzip)."""
    data = bytearray(size)
    have = [False] * ((size + 231) // 232)
    chunk = 232
    for attempt in range(20):
        missing = [i for i, h in enumerate(have) if not h]
        if not missing:
            break
        # zusammenhängende Lücken als je eine Anfrage
        runs, start = [], missing[0]
        for a, b in zip(missing, missing[1:] + [None]):
            if b != a + 1:
                runs.append((start, a))
                start = b
        for s, e in runs:
            ofs = s * chunk
            link.send(struct.pack("<BHII", MSG_LOG_REQUEST_DATA, num, ofs, (e - s + 1) * chunk))
            for mac, d in link.frames(0.5, lambda d: d[0] == MSG_LOG_DATA):
                if mac and d[0] == MSG_LOG_DATA:
                    _, n, o, c = LOG_DATA_HDR.unpack_from(d)
                    if n != num or c == 0:
                        continue
                    data[o:o + c] = d[8:8 + c]
                    have[o // chunk] = True
                    if progress:
                        print(f"\r  Log {num}: {sum(have) * 100 // len(have)} %", end="", flush=True)
                    if o // chunk >= e:
                        break
    if progress:
        print()
    if not all(have):
        raise RuntimeError(f"Log {num}: {have.count(False)} Blöcke fehlen")
    return bytes(data)


def parse_log(blob):
    """Log-Datei -> (Kopf als dict, Liste von SI-Tupeln)."""
    magic, ver, rate, ssize, flags, num, cnt, impact, dur, maxg, _ = HEADER.unpack_from(blob)
    if magic != b"FDR1":
        raise ValueError("keine FDR-Datei")
    hdr = dict(version=ver, rate_hz=rate, flags=flags, log_num=num, sample_count=cnt,
               impact_ms=impact, duration_ms=dur, max_g=maxg / 1000)
    n = (len(blob) - HEADER.size) // ssize
    samples = [sample_to_si(SAMPLE.unpack_from(blob, HEADER.size + i * ssize)) for i in range(n)]
    return hdr, samples


def write_csv(path, samples):
    with open(path, "w") as f:
        f.write(CSV_HEADER + "\n")
        for s in samples:
            f.write("{:.3f},{:.3f},{:.3f},{:.3f},{:.1f},{:.1f},{:.1f},{:.2f},{:.2f}\n".format(*s))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-p", "--port", default="/dev/ttyACM0")
    ap.add_argument("cmd", choices=["list", "download", "erase", "monitor", *CMD])
    ap.add_argument("arg", nargs="?")
    a = ap.parse_args()
    link = Link(a.port)

    if a.cmd == "monitor":
        for mac, d in link.frames(1e9):
            print(d if mac is None else decode(d))

    elif a.cmd in CMD:
        link.send(bytes([MSG_COMMAND, CMD[a.cmd]]))
        for mac, d in link.frames(3.0 if a.cmd == "level" else 1.5, lambda d: d[0] == MSG_STATUSTEXT):
            if mac and d[0] == MSG_STATUSTEXT:
                print(d[1:].decode(errors="replace"))
                break

    elif a.cmd == "list":
        logs = list_logs(link)
        if not logs:
            print("keine Logs")
        for e in logs:
            print(f"Log {e['num']:5d}  {e['duration_ms'] / 1000:7.1f} s  {e['size'] // 1024:5d} kB  "
                  f"max {e['max_g']:.1f} g  {flags_text(e['flags'])}")

    elif a.cmd == "download":
        logs = list_logs(link)
        want = logs if a.arg == "all" else [e for e in logs if str(e["num"]) == a.arg]
        if not want:
            sys.exit(f"Log {a.arg} nicht gefunden")
        for e in want:
            hdr, samples = parse_log(download(link, e["num"], e["size"]))
            path = f"fdr_log{e['num']:05d}.csv"
            write_csv(path, samples)
            print(f"  -> {path}: {len(samples)} Punkte, {hdr['rate_hz']} Hz, {flags_text(hdr['flags'])}")

    elif a.cmd == "erase":
        if not a.arg:
            sys.exit("erase <nummer|all>")
        link.send(struct.pack("<BH", MSG_LOG_ERASE, 0xFFFF if a.arg == "all" else int(a.arg)))
        for mac, d in link.frames(1.5, lambda d: d[0] == MSG_STATUSTEXT):
            if mac and d[0] == MSG_STATUSTEXT:
                print(d[1:].decode(errors="replace"))
                break
        else:
            print("keine Antwort")


if __name__ == "__main__":
    main()
