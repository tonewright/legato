# SPDX-FileCopyrightText: 2026 stringwright
# SPDX-License-Identifier: GPL-3.0-or-later

"""Replay synthetic metre-space poses, archive the CSV and plot tip motion."""
from array import array
import csv
import io
import math
import subprocess
import sys
from pathlib import Path

RIG = """kind,group,parent,jx,jy,jz,tx,ty,tz,radius
spring,0,-,0,0,0,0,0,-.08,0
spring,0,0,0,0,-.08,0,0,-.16,0
cloth,1,-,.2,0,0,.2,0,-.1,0
cloth,1,2,.2,0,-.1,.2,0,-.2,0
capsule,1,-,.24,0,-.1,.24,0,-.25,.025
"""
CASES = ("loop", "run", "stop", "turn", "land", "orbit", "jump", "swap", "gap")


def clip(case, rate):
    data = ["time_us,reset,slot,m00,m01,m02,m03,m10,m11,m12,m13,m20,m21,m22,m23"]
    t, i, previous = 0, 0, -1
    while t <= 2_000_000:
        sec = t / 1e6
        u = min(sec, 1)
        x = z = angle = 0
        if case in ("loop", "run"):
            x = .02 * math.sin(4 * math.pi * u)
            z = .025 * math.sin(6 * math.pi * u)
            if case == "run":
                x += 2 * u
        elif case == "turn":
            angle = math.pi * u
        elif case == "stop":
            x = 2 * u
        elif case == "land":
            z = 3 * (1 - u)
            angle = 0.55
        elif case in ("jump", "swap"):
            x = u + (2 if case == "jump" and sec >= 1 else 0)
        c, s = math.cos(angle), math.sin(angle)
        stamp = t + 200000 * int(case == "gap" and sec >= 1)
        reset = int(case == "swap" and t >= 1000000 and previous < 1000000)
        for k in range(5):
            if case == "loop" and k in (1, 3):
                # Compose the child about its animated joint. The capsule stays on the parent.
                theta = .12 * math.sin(4 * math.pi * u)
                ca, sa = math.cos(theta), math.sin(theta)
                a, b = (0., -.08) if k == 1 else (.2, -.1)
                tx, tz = x + a*(1-ca) - b*sa, z + a*sa + b*(1-ca)
                data.append(f"{stamp},{reset},{k},{ca},0,{sa},{tx},0,1,0,0,{-sa},0,{ca},{tz}")
            else:
                data.append(f"{stamp},{reset},{k},{c},0,{s},{x},0,1,0,0,{-s},0,{c},{z}")
        previous = t
        i += 1
        t = round(i * 1e6 / rate) if rate else t + (8000, 13333, 33000, 11000)[i % 4]
    return "\n".join(data) + "\n"


def contacts(data):
    """Transform the rig's capsules with the same palette the solver receives."""
    rig = list(csv.DictReader(io.StringIO(RIG)))
    frames = {}
    for pose in csv.DictReader(io.StringIO(data)):
        link = rig[int(pose["slot"])]
        if link["kind"] != "capsule":
            continue
        matrix = [array("f", (float(pose[f"m{i}{j}"]) for j in range(4))) for i in range(3)]

        def endpoint(prefix):
            point = [float(link[prefix + k]) for k in "xyz"] + [1.]
            return tuple(sum(a*b for a, b in zip(row, point)) for row in matrix)

        scale = max(math.hypot(*axis) for axis in list(zip(*matrix))[:3])
        key = pose["time_us"], link["group"]
        frames.setdefault(key, []).append((endpoint("j"), endpoint("t"), scale * float(link["radius"])))
    return frames


def stats(rows):
    times = [int(r["time_us"]) / 1000 for r in rows]
    offsets = [float(r["offset_mm"]) for r in rows]
    last = max([0] + [t - 1000 for t, d in zip(times, offsets) if d > .5])
    peak = max(offsets)
    # Estimate lag from the periodic component of the keyed loop on a uniform grid.
    lag = ""
    if rows[0]["case"] == "loop" and rows[0]["rate"]:
        def phase(key):
            samples = [(float(r[key]), 4 * math.pi * t / 1000) for t, r in zip(times, rows) if t < 1000]
            return math.atan2(sum(x * math.cos(a) for x, a in samples), sum(x * math.sin(a) for x, a in samples))
        lag = round(math.remainder(phase("off_x") - phase("x"), math.tau) * 1000 / (4 * math.pi), 3)
    depth = 0
    if rows[0]["mode"] == "cloth":
        for r in rows:
            x, y, z = (float(r[k]) for k in "xyz")
            for start, end, radius in r["contacts"]:
                v = [p - a for p, a in zip((x, y, z), start)]
                axis = [b - a for a, b in zip(start, end)]
                length2 = sum(q*q for q in axis)
                along = sum(p*q for p, q in zip(v, axis)) / length2 if length2 else 0
                fraction = max(0, min(1, along))
                depth = max(depth, radius - math.dist(v, [fraction * k for k in axis]))
    return round(peak, 6), round(last, 3), lag, round(depth * 1000, 6)


def graph(series, dest):
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="1040" height="900" font-family="sans-serif" font-size="14">',
           '<rect width="100%" height="100%" fill="white"/>',
           '<text x="30" y="30" font-size="20">Tip motion · 60 Hz · metres converted to mm</text>']
    for i, (case, key) in enumerate([("loop", "x"), ("stop", "offset_mm"), ("land", "offset_mm")]):
        for j, slot in enumerate((1, 3)):
            x, y = 30 + 510 * j, 80 + 275 * i
            names = ["classic", "directional"] if slot == 1 else ["cloth"]
            rows = series[case, 60, slot, names[0]]
            tracks = {"off": [1000 * float(r["off_x"]) if key == "x" else 0 for r in rows]}
            for mode in names:
                tracks[mode] = [float(r[key]) * (1000 if key == "x" else 1) for r in series[case, 60, slot, mode]]
            low = min(map(min, tracks.values()))
            high = max(map(max, tracks.values()))
            svg.append(f'<text x="{x}" y="{y}">{case} · {"horizontal position" if key=="x" else "added distance"} · {low:.1f} to {high:.1f} mm</text>')
            for k, (name, values) in enumerate(tracks.items()):
                points = " ".join(f"{x+440*t/120:.1f},{y+190-160*(v-low)/max(.001,high-low):.1f}" for t,v in enumerate(values))
                color = ["#777777","#006ab8","#bb3712"][k]
                svg.append(f'<polyline points="{points}" stroke="{color}" fill="none" stroke-width="2"/><text x="{x+k*100}" y="{y+215}" fill="{color}">{name}</text>')
            svg.append(f'<text x="{x+365}" y="{y+215}">0 – 2 s</text>')
    dest.write_text("\n".join(svg + ["</svg>"]), encoding="utf-8")


def run(exe, folder, weight):
    folder.mkdir(exist_ok=True, parents=True)
    rig = folder / "rig.csv"
    rig.write_text(RIG, encoding="utf-8")
    series = {}
    for rate in (30, 60, 120, 144, 0):
        for case in CASES:
            data = clip(case, rate)
            result = subprocess.run([exe, str(rig), weight], input=data, text=True, capture_output=True, check=True)
            if rate == 60:
                (folder / f"{case}.csv").write_text(result.stdout, encoding="utf-8")
            frames = contacts(data)
            for r in csv.DictReader(io.StringIO(result.stdout)):
                slot = int(r["slot"])
                if r["mode"] == "cloth":
                    r["contacts"] = frames.get((r["time_us"], r["group"]), ())
                r.update(rate=rate, case=case)
                series.setdefault((case,rate,slot,r["mode"]), []).append(r)
    with (folder / "summary.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow("case,hz,slot,mode,peak_mm,last_above_half_mm_ms,lag_ms,penetration_mm".split(","))
        for key, rows in series.items():
            values = stats(rows)
            if key[0] == "orbit" and values[0] > 1e-6:
                raise ValueError("fixed world pose moved")
            writer.writerow((*key, *values))
    graph(series, folder / "motion.svg")


if __name__ == "__main__":
    run(sys.argv[1], Path(sys.argv[2]), sys.argv[3] if len(sys.argv)>3 else "1")
