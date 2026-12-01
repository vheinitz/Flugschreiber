#!/usr/bin/env python3
"""Live-Anzeige für den Flugschreiber (flugschreiber.ino), direkt per USB oder über die Bodenstation.

Links: künstlicher Horizont (Fluglageanzeiger) aus Roll/Pitch.
Rechts: Zeitverläufe der Beschleunigung (ax, ay, az, |a|) und der Lagewinkel.
Die Live-Telemetrie (10 Hz) wird zusätzlich als CSV mitgeschrieben.
Achsen nach DIN 9300: x vorn, y rechts, z unten (in Ruhe az = -1 g).

Tasten im Fenster:
    l   Einbaulage-Korrektur: Flugzeug waagerecht hinstellen, dann drücken
    c   Einbaulage-Korrektur löschen

Aufruf:
    python3 lage_viewer.py                    # Port /dev/ttyACM0
    python3 lage_viewer.py -p /dev/ttyACM1 -w 60 -o flug1.csv
"""
import argparse
import collections
import math
import threading
import time

import matplotlib.pyplot as plt
import numpy as np
import serial
from matplotlib.animation import FuncAnimation
from matplotlib.patches import Polygon

import fdr

RATE_HZ = 10  # Rate von MSG_LIVE


def reader(port, buf, lock, logfile, stop, link):
    """Liest MSG_LIVE-Frames; läuft im Thread, damit die GUI nicht blockiert."""
    while not stop.is_set():
        try:
            with serial.Serial(port, 115200, timeout=1) as ser:
                print(f"verbunden: {port}")
                link["ser"] = ser
                while not stop.is_set():
                    line = ser.readline().decode(errors="replace").strip()
                    if not line:
                        continue
                    if line.startswith("#"):
                        print(line)
                        continue
                    parts = line.split(" ")
                    if len(parts) != 3 or parts[0] != "RX":
                        continue
                    try:
                        d = bytes.fromhex(parts[2])
                    except ValueError:
                        continue
                    if d[0] != fdr.MSG_LIVE or len(d) < 2 + fdr.SAMPLE.size:
                        continue
                    vals = list(fdr.sample_to_si(fdr.SAMPLE.unpack_from(d, 2)))
                    logfile.write("{:.3f},{:.3f},{:.3f},{:.3f},{:.1f},{:.1f},{:.1f},{:.2f},{:.2f}\n".format(*vals))
                    vals[0] *= 1000  # Anzeige rechnet in ms
                    with lock:
                        buf.append(vals)
        except serial.SerialException as e:
            link["ser"] = None
            # ESP-Reset oder Kabel ab: kurz warten und neu verbinden.
            print(f"Port nicht verfügbar ({e}), neuer Versuch ...")
            time.sleep(1)


def horizon_polys(roll, pitch):
    """Himmel/Boden-Polygone für den künstlichen Horizont.

    Pitch hoch -> Horizont wandert nach unten; Roll rechts -> Horizont kippt
    gegen den Uhrzeigersinn (so sieht es der Pilot).
    """
    k = 1.0 / 45.0          # 45° Pitch = halbe Anzeigehöhe
    y0 = -pitch * k
    big = 5.0
    ground = np.array([[-big, y0], [big, y0], [big, y0 - big], [-big, y0 - big]])
    sky = np.array([[-big, y0], [big, y0], [big, y0 + big], [-big, y0 + big]])
    a = math.radians(roll)
    rot = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    return sky @ rot.T, ground @ rot.T


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-p", "--port", default="/dev/ttyACM0")
    ap.add_argument("-w", "--window", type=float, default=30, help="angezeigtes Zeitfenster in s")
    ap.add_argument("-o", "--out", default=time.strftime("lage_%Y%m%d_%H%M%S.csv"), help="CSV-Logdatei")
    args = ap.parse_args()

    buf = collections.deque(maxlen=int(args.window * RATE_HZ))
    lock = threading.Lock()
    stop = threading.Event()
    link = {"ser": None}  # offener Port, damit die GUI Befehle senden kann
    logfile = open(args.out, "w", buffering=1)
    logfile.write(fdr.CSV_HEADER + "\n")
    print(f"Log: {args.out}")
    th = threading.Thread(target=reader, args=(args.port, buf, lock, logfile, stop, link), daemon=True)
    th.start()

    fig = plt.figure(figsize=(13, 6))
    fig.canvas.manager.set_window_title("Lage-Logger")
    gs = fig.add_gridspec(2, 2, width_ratios=[1, 1.8])

    # Künstlicher Horizont
    axh = fig.add_subplot(gs[:, 0])
    axh.set_xlim(-1, 1)
    axh.set_ylim(-1, 1)
    axh.set_aspect("equal")
    axh.set_xticks([])
    axh.set_yticks([])
    axh.set_title("Fluglage")
    sky_p = Polygon(np.zeros((4, 2)), color="#4a90d9")
    gnd_p = Polygon(np.zeros((4, 2)), color="#8b5a2b")
    axh.add_patch(sky_p)
    axh.add_patch(gnd_p)
    pitch_lines = [axh.plot([], [], color="white", lw=1)[0] for _ in range(4)]
    axh.plot([-0.5, -0.15, -0.08, 0, 0.08, 0.15, 0.5], [0, 0, -0.08, 0, -0.08, 0, 0],
             color="yellow", lw=3, zorder=5)  # Flugzeugsymbol, fest
    txt = axh.text(0, -0.92, "", ha="center", color="white", fontsize=12, zorder=6,
                   bbox=dict(facecolor="black", alpha=0.5))

    # Beschleunigung
    axa = fig.add_subplot(gs[0, 1])
    axa.set_ylabel("Beschleunigung [g]")
    axa.grid(True)
    la = {n: axa.plot([], [], label=n)[0] for n in ["ax", "ay", "az", "|a|"]}
    la["|a|"].set_color("black")
    la["|a|"].set_linestyle("--")
    axa.legend(loc="upper left", ncol=4)

    # Lagewinkel
    axl = fig.add_subplot(gs[1, 1], sharex=axa)
    axl.set_ylabel("Winkel [°]")
    axl.set_xlabel("Zeit [s]")
    axl.grid(True)
    ll = {n: axl.plot([], [], label=n)[0] for n in ["Roll", "Pitch"]}
    axl.legend(loc="upper left", ncol=2)
    fig.tight_layout()

    def update(_):
        with lock:
            if not buf:
                return []
            d = np.array(buf)
        t = (d[:, 0] - d[-1, 0]) / 1000.0  # Sekunden relativ zu jetzt
        ax_, ay_, az_ = d[:, 1], d[:, 2], d[:, 3]
        for n, y in zip(["ax", "ay", "az", "|a|"], [ax_, ay_, az_, np.sqrt(ax_**2 + ay_**2 + az_**2)]):
            la[n].set_data(t, y)
        ll["Roll"].set_data(t, d[:, 7])
        ll["Pitch"].set_data(t, d[:, 8])
        axa.set_xlim(-args.window, 0)
        axa.relim()
        axa.autoscale_view(scalex=False)
        axl.relim()
        axl.autoscale_view(scalex=False)

        roll, pitch = d[-1, 7], d[-1, 8]
        sky, gnd = horizon_polys(roll, pitch)
        sky_p.set_xy(sky)
        gnd_p.set_xy(gnd)
        # Pitch-Leiter bei ±10° und ±20°
        a = math.radians(roll)
        for line, p in zip(pitch_lines, [-20, -10, 10, 20]):
            y = (p - pitch) / 45.0
            w = 0.25 if abs(p) == 20 else 0.15
            xs = np.array([-w, w])
            ys = np.array([y, y])
            line.set_data(xs * math.cos(a) - ys * math.sin(a), xs * math.sin(a) + ys * math.cos(a))
        txt.set_text(f"Roll {roll:+6.1f}°   Pitch {pitch:+6.1f}°")
        return []

    def on_key(ev):
        cmd = {"l": fdr.CMD["level"], "c": fdr.CMD["clear"]}.get(ev.key)
        ser = link["ser"]
        if cmd and ser:
            try:
                ser.write(b"TX " + bytes([fdr.MSG_COMMAND, cmd]).hex().encode() + b"\n")
            except serial.SerialException as e:
                print(f"Senden fehlgeschlagen: {e}")

    fig.canvas.mpl_connect("key_press_event", on_key)
    # matplotlib belegt 'l' (y-Achse log) und 'c' (Ansicht zurück) selbst - freigeben.
    for km in [k for k in plt.rcParams if k.startswith("keymap.")]:
        plt.rcParams[km] = [k for k in plt.rcParams[km] if k not in ("l", "c")]
    fig.text(0.01, 0.01, "Taste l: Einbaulage kalibrieren (waagerecht!)   c: löschen", fontsize=9)

    _anim = FuncAnimation(fig, update, interval=100, cache_frame_data=False)
    try:
        plt.show()
    finally:
        stop.set()
        th.join(timeout=2)
        logfile.close()


if __name__ == "__main__":
    main()
