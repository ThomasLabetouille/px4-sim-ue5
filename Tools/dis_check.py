#!/usr/bin/env python3
"""SIM-DIS-002: the DIS output of a flight, decoded by Open-DIS (not by our encoder), against the truth log.

  dis_check.py record FILE [--port 3000]   receive PDUs until SIGTERM/SIGINT, store them raw
  dis_check.py check LOG_DIR FILE          decode, compare with LOG_DIR/truth.csv, write dis_report.md

Everything on the checking side is independent of Interop/src/dis.cpp: Open-DIS parses the octets, and
the ECEF -> NED conversion below is written again from the WGS84 definition. Needs `pip install opendis`.
"""
import bisect
import csv
import json
import math
import os
import signal
import socket
import struct
import sys

PERIOD_S = 0.050
TS_UNIT_S = 3600.0 / 2 ** 31   # DIS timestamp resolution, 1.676 us
TOL_PERIOD_S = 2e-6            # one timestamp unit, rounded up
TOL_POS_M = 0.01
WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)


def record(path, port):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", port))
    sock.settimeout(0.2)
    stop = []
    signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
    signal.signal(signal.SIGINT, lambda *_: stop.append(1))
    n = 0
    with open(path, "wb") as f:
        while not stop:
            try:
                data = sock.recv(2048)
            except socket.timeout:
                continue
            f.write(struct.pack(">H", len(data)) + data)
            f.flush()
            n += 1
    print(f"{n} datagrams recorded in {path}")
    return 0


def read_datagrams(path):
    out = []
    with open(path, "rb") as f:
        while True:
            h = f.read(2)
            if len(h) < 2:
                return out
            (n,) = struct.unpack(">H", h)
            out.append(f.read(n))


def lla_to_ecef(lat, lon, h):
    n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * math.sin(lat) ** 2)
    return ((n + h) * math.cos(lat) * math.cos(lon),
            (n + h) * math.cos(lat) * math.sin(lon),
            (n * (1.0 - WGS84_E2) + h) * math.sin(lat))


def ecef_to_ned(p, home):
    lat, lon, h = home
    o = lla_to_ecef(lat, lon, h)
    d = [p[k] - o[k] for k in range(3)]
    sl, cl, so, co = math.sin(lat), math.cos(lat), math.sin(lon), math.cos(lon)
    return (-sl * co * d[0] - sl * so * d[1] + cl * d[2],
            -so * d[0] + co * d[1],
            -cl * co * d[0] - cl * so * d[1] - sl * d[2])


def interp(ts, rows, t):
    i = bisect.bisect_left(ts, t)
    if i == 0 or i >= len(ts):
        return None
    a, b = rows[i - 1], rows[i]
    w = (t - ts[i - 1]) / (ts[i] - ts[i - 1])
    return tuple(a[k] + w * (b[k] - a[k]) for k in ("pn", "pe", "pd"))


def check(log_dir, path):
    from opendis.PduFactory import createPdu

    with open(os.path.join(log_dir, "truth_meta.json")) as f:
        meta = json.load(f)
    home = (math.radians(meta["home_lat_deg"]), math.radians(meta["home_lon_deg"]), meta["home_alt_m"])
    with open(os.path.join(log_dir, "truth.csv")) as f:
        rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(f)]
    ts = [r["t"] for r in rows]

    grams = read_datagrams(path)
    pdus, bad = [], 0
    for g in grams:
        p = createPdu(g)
        if p is None or p.pduType != 1 or p.protocolVersion != 7 or p.length != 144 or len(g) != 144:
            bad += 1
            continue
        pdus.append(p)
    times = [(p.timestamp >> 1) * TS_UNIT_S for p in pdus]
    gaps = [b - a for a, b in zip(times, times[1:])]
    worst_gap = max((abs(g - PERIOD_S) for g in gaps), default=float("nan"))
    lost = sum(max(0, round(g / PERIOD_S) - 1) for g in gaps)
    errs = []
    for p, t in zip(pdus, times):
        ref = interp(ts, rows, t)
        if ref is None:
            continue
        loc = p.entityLocation
        ned = ecef_to_ned((loc.x, loc.y, loc.z), home)
        errs.append(math.dist(ned, ref))
    worst_pos = max(errs, default=float("nan"))
    markings = sorted({bytes(p.marking.characters).rstrip(b"\0").decode("ascii", "replace") for p in pdus})

    checks = [
        ("every datagram is a DIS 7 Entity State PDU of 144 octets", bad == 0 and len(pdus) > 0,
         f"{len(pdus)} PDUs, {bad} rejected", "0 rejected"),
        ("one PDU every 50 ms of simulated time", len(gaps) > 0 and worst_gap <= TOL_PERIOD_S and lost == 0,
         f"worst deviation {worst_gap * 1e6:.2f} us, {lost} lost", f"<= {TOL_PERIOD_S * 1e6:.0f} us, 0 lost"),
        ("position decoded by Open-DIS vs truth (NED of home)", len(errs) > 0 and worst_pos <= TOL_POS_M,
         f"worst {worst_pos * 1e3:.3f} mm over {len(errs)} PDUs", f"<= {TOL_POS_M * 1e3:.0f} mm"),
    ]
    ok = all(c[1] for c in checks)
    lines = [f"# SIM-DIS-002 — {'PASS' if ok else 'FAIL'}", "",
             f"Décodeur : Open-DIS (Python). Marquage reçu : {', '.join(markings) or '—'}. "
             f"Durée couverte : {times[0] if times else 0:.2f} à {times[-1] if times else 0:.2f} s.", "",
             "| Critère | Verdict | Mesuré | Limite |", "| --- | --- | --- | --- |"]
    lines += [f"| {c[0]} | {'PASS' if c[1] else 'FAIL'} | {c[2]} | {c[3]} |" for c in checks]
    text = "\n".join(lines) + "\n"
    with open(os.path.join(log_dir, "dis_report.md"), "w") as f:
        f.write(text)
    print(text)
    return 0 if ok else 1


def main():
    if len(sys.argv) >= 3 and sys.argv[1] == "record":
        port = int(sys.argv[sys.argv.index("--port") + 1]) if "--port" in sys.argv else 3000
        return record(sys.argv[2], port)
    if len(sys.argv) == 4 and sys.argv[1] == "check":
        return check(sys.argv[2], sys.argv[3])
    print(__doc__)
    return 2


if __name__ == "__main__":
    sys.exit(main())
