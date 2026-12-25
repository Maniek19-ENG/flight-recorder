#!/usr/bin/env python3
"""FR-1 flight recorder tool.

  fr1.py download PORT flash.bin        read the recorder over RS-485 (needs pyserial)
  fr1.py decode   flash.bin out_dir     one CSV per flight, plus a summary
  fr1.py plot     flight.csv out.png    height, speed and acceleration over time (needs matplotlib)
"""
import csv
import math
import struct
import sys
from pathlib import Path

PAGE, REC = 256, 32
MAGIC = 0x31524C46
HEAD = struct.Struct("<IHHI2f3f3f2f8H")
RECORD = struct.Struct("<BBHI3h3hihhHH")
STATES = ["calibrating", "pad", "boost", "coast", "descent", "landed"]
COLUMNS = ["t_s", "state", "ax_g", "ay_g", "az_g", "gx_dps", "gy_dps", "gz_dps",
           "pressure_pa", "temp_c", "baro_height_m", "height_m", "vbat_v"]


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021 if crc & 0x8000 else crc << 1) & 0xFFFF
    return crc


def decode(blob):
    """Returns a list of flights: dict(header, rows, bad, gaps)."""
    if blob.startswith(b"DATA "):
        blob = blob.split(b"\n", 1)[1]
    flights = []
    for off in range(0, len(blob) - PAGE + 1, PAGE):
        page = blob[off:off + PAGE]
        if struct.unpack_from("<I", page)[0] == MAGIC and crc16(page[:254]) == struct.unpack_from("<H", page, 254)[0]:
            f = HEAD.unpack_from(page)
            flights.append(dict(version=f[1], start_ms=f[3], ref_pa=f[4], g_ref=f[5], up=f[6:9], gyro_bias=f[9:12],
                                acc_lsb=f[12], gyr_lsb=f[13], rows=[], bad=0, gaps=0, seq=None))
            continue
        if not flights:
            continue
        fl = flights[-1]
        for i in range(0, PAGE, REC):
            raw = page[i:i + REC]
            if raw[0] == 0xFF:
                continue
            r = RECORD.unpack(raw)
            if raw[0] != 0xA5 or crc16(raw[:30]) != r[-1]:
                fl["bad"] += 1
                continue
            if fl["seq"] is not None and r[2] != (fl["seq"] + 1) & 0xFFFF:
                fl["gaps"] += 1
            fl["seq"] = r[2]
            baro = 44330 * (1 - (r[10] / fl["ref_pa"]) ** 0.190295) if r[10] > 0 else math.nan
            fl["rows"].append([((r[3] - fl["start_ms"]) & 0xFFFFFFFF if r[3] >= fl["start_ms"] else r[3] - fl["start_ms"]) / 1000,
                               STATES[r[1]] if r[1] < len(STATES) else r[1],
                               *(round(a * fl["acc_lsb"], 4) for a in r[4:7]), *(round(g * fl["gyr_lsb"], 2) for g in r[7:10]),
                               r[10], r[11] / 100, round(baro, 2), r[12] / 10, r[13] / 1000])
    return flights


def summary(fl):
    rows = fl["rows"]
    first = {}
    for r in rows:
        first.setdefault(r[1], r[0])
    top = max(rows, key=lambda r: r[11])
    acc = max(math.sqrt(r[2] ** 2 + r[3] ** 2 + r[4] ** 2) for r in rows)
    out = [f"{len(rows)} records, {fl['bad']} damaged, {fl['gaps']} gaps",
           f"highest point {top[11]:.1f} m at {top[0]:.2f} s, largest acceleration {acc:.1f} g"]
    out += [f"  {s:<8} from {t:8.2f} s" for s, t in first.items()]
    return "\n".join(out)


def cmd_decode(src, out):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    flights = decode(Path(src).read_bytes())
    if not flights:
        sys.exit("no flight found in this file")
    for n, fl in enumerate(flights, 1):
        print(f"flight {n}: " + (summary(fl) if fl["rows"] else "no records"))
        with open(out / f"flight{n}.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(COLUMNS)
            w.writerows(fl["rows"])


def cmd_plot(src, out, note=""):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    rows = list(csv.DictReader(open(src)))
    t = [float(r["t_s"]) for r in rows]
    h = [float(r["height_m"]) for r in rows]
    acc = [math.sqrt(sum(float(r[k]) ** 2 for k in ("ax_g", "ay_g", "az_g"))) for r in rows]
    n = 21                                                      # speed: slope of the height over about 0.2 s
    v = [(h[min(i + n, len(h) - 1)] - h[max(i - n, 0)]) / max(t[min(i + n, len(h) - 1)] - t[max(i - n, 0)], 1e-6) for i in range(len(h))]
    ink, muted, grid, blue = "#1f2328", "#656d76", "#e4e7eb", "#2a6fdb"
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 11, "text.color": ink, "axes.labelcolor": muted,
                         "xtick.color": muted, "ytick.color": muted})
    fig, axes = plt.subplots(3, 1, figsize=(10, 8.4), sharex=True, gridspec_kw=dict(height_ratios=[1.6, 1, 1], hspace=0.28))
    starts = {}
    for ti, r in zip(t, rows):
        starts.setdefault(r["state"], ti)
    for ax, y, title in zip(axes, (h, v, acc), ("Height above the pad, m", "Vertical speed, m/s", "Acceleration (length of the vector), g")):
        ax.plot(t, y, color=blue, lw=1.8 if ax is not axes[2] else 1.0)
        ax.set_title(title, loc="left", fontsize=12, color=ink)
        ax.grid(axis="y", color=grid, lw=0.8)
        ax.set_axisbelow(True)
        for s in ax.spines.values():
            s.set_visible(False)
        for ti in list(starts.values())[1:]:
            ax.axvline(ti, color=muted, lw=0.7, ls=(0, (2, 3)))
        ax.margins(x=0.01)
    top = max(range(len(h)), key=h.__getitem__)
    axes[0].plot(t[top], h[top], "o", color=blue, ms=6, mec="white", mew=1.5)
    axes[0].annotate(f"{h[top]:.0f} m", (t[top], h[top]), xytext=(10, 2), textcoords="offset points", fontweight="bold")
    axes[0].set_ylim(top=h[top] * 1.18)
    names = [(s, ti) for s, ti in starts.items() if s != "pad"]
    ends = [ti for _, ti in names[1:]] + [t[-1]]
    span = t[-1] - t[0]
    for (s, ti), end in zip(names, ends):
        if (end - ti) / span > 0.05:
            axes[0].text((ti + end) / 2, h[top] * 1.1, s, ha="center", color=muted, fontsize=10)
    axes[2].set_xlabel("Time since launch detection, s")
    fig.suptitle("FR-1 flight log" + (f": {note}" if note else ""), x=0.125, y=0.955, ha="left", fontsize=14, fontweight="bold")
    fig.savefig(out, dpi=150, bbox_inches="tight", facecolor="white")


def cmd_download(port, out):
    import serial
    with serial.Serial(port, 460800, timeout=3) as s:
        s.write(b"\nDUMP\n")
        while True:                                             # telemetry lines may come first
            line = s.readline()
            if not line:
                sys.exit("no answer: check A / B, power, and that the recorder is on the ground")
            if line.startswith(b"DATA "):
                break
        size, got = int(line[5:]), b""
        while len(got) < size:
            part = s.read(min(4096, size - len(got)))
            if not part:
                sys.exit(f"stopped after {len(got)} of {size} bytes")
            got += part
            print(f"\r{len(got) * 100 // max(size, 1)} %", end="", flush=True)
    Path(out).write_bytes(got)
    print(f"\n{size} bytes saved to {out}")


if __name__ == "__main__":
    cmds = {"download": (cmd_download, 2, 2), "decode": (cmd_decode, 2, 2), "plot": (cmd_plot, 2, 3)}
    a = sys.argv[1:]
    if not a or a[0] not in cmds or not cmds[a[0]][1] <= len(a) - 1 <= cmds[a[0]][2]:
        sys.exit(__doc__)
    cmds[a[0]][0](*a[1:])
