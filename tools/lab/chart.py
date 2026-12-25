# SPDX-FileCopyrightText: 2026 stringwright
# SPDX-License-Identifier: GPL-3.0-or-later

"""Render a benchmark CSV to SVG on stdout. Run with Python 3.11 or later."""

import csv
import math
import sys
from html import escape

with open(sys.argv[1], encoding="utf-8-sig") as file:
    rows = list(csv.DictReader(file))
data = {}
for row in rows:
    data.setdefault(row["case"], {})[int(row["hz"])] = float(row["frame_us"])
assert len(data) == 8 and all(sorted(rates) == [30, 60, 144] for rates in data.values())
colors = {30: "#e57540", 60: "#028573", 144: "#495bd4"}
print('<svg xmlns="http://www.w3.org/2000/svg" width="860" height="438" viewBox="0 0 860 438">')
print('<title>Median CPU time per frame in microseconds on a logarithmic scale</title>')
print('<rect width="100%" height="100%" fill="#fafbff" rx="14"/>')
print('<g font-family="system-ui,sans-serif" font-size="14" fill="#192441">')
print('<text x="24" y="36" font-size="18" font-weight="600">CPU time per frame · microseconds (log scale)</text>')
top = math.ceil(math.log10(max(max(r.values()) for r in data.values())))
bottom = min(0, math.floor(math.log10(min(min(r.values()) for r in data.values()))))
for power in range(bottom, top + 1):
    x = 173 + 510 * (power - bottom) / (top - bottom)
    print(f'<path d="M{x} 62v332" stroke="#dce1ed"/>')
    print(f'<text x="{x}" y="419" text-anchor="middle">{10**power:,}</text>')
for i, (rate, color) in enumerate(colors.items()):
    print(f'<text x="{540+i*100}" y="36" fill="{color}" font-weight="600">● {rate} Hz</text>')
for i, (name, rates) in enumerate(data.items()):
    y = 81 + i * 42
    print(f'<text x="24" y="{y+5}">{escape(name)}</text>')
    for j, (rate, color) in enumerate(colors.items()):
        x = 173 + 510 * (math.log10(rates[rate]) - bottom) / (top - bottom)
        print(f'<circle cx="{x:.2f}" cy="{y+j*10-10}" r="4.4" fill="{color}"><title>{rates[rate]} µs</title></circle>')
    print(f'<text x="831" y="{y+5}" fill="#016c60" text-anchor="end">{rates[60]:,.2f} at 60 Hz</text>')
print('</g></svg>')
