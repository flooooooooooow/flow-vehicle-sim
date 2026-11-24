#!/usr/bin/env python3
"""Extract the published 2014 Mazda SKYACTIV 2.0 L engine data from the US EPA document
"Process for Generating Engine Fuel Consumption Map (Mazda SKYACTIV 2.0L engine using Tier 2 fuel)"
(epa.gov, version 11-28-2016). Input is the text from `pdftotext -layout`.

Writes examples/engine/data/skyactiv_wot_epa.csv (full-load torque curve) and
examples/engine/data/skyactiv_fuel_map_epa.csv (steady-state fuel flow map).

Usage: extract_epa.py epa.txt outdir
"""
import re
import sys

text = open(sys.argv[1]).read()
out = sys.argv[2]
RADPS_TO_RPM = 9.549296585513721
LHV_EPA = 42.887e6  # J/kg, "energy_density_MJpkg: 42.887" in the same document


def block(name):
    m = re.search(re.escape(name) + r"\s*=\s*\[(.*?)\];", text, re.S)
    return m.group(1)


def nums(s):
    return [float(x) for x in re.findall(r"[-+]?\d+\.?\d*(?:[eE][-+]?\d+)?", s)]


wot_w = nums(block("engine.full_throttle_speed_radps"))
wot_t = nums(block("engine.full_throttle_torque_Nm"))
with open(out + "/skyactiv_wot_epa.csv", "w") as f:
    f.write("rpm,torque_Nm\n")
    for w, t in zip(wot_w, wot_t):
        if w > 0 and t > 0:
            f.write("%.1f,%.3f\n" % (w * RADPS_TO_RPM, t))

sp = nums(block("engine.fuel_map_speed_radps"))
tq = nums(block("engine.fuel_map_torque_Nm"))
g = block("engine.fuel_map_gps")
g = re.sub(r"NCAT.*?\n|National Vehicle.*?\n|Process for Generating.*?\n|\(Mazda SKYACTIV.*?\n", "", g)
rows = [nums(r) for r in g.split(";") if r.strip()]
assert len(rows) == len(tq) and all(len(r) == len(sp) for r in rows)
with open(out + "/skyactiv_fuel_map_epa.csv", "w") as f:
    f.write("rpm,torque_Nm,fuel_gps,bsfc_g_per_kWh,bte\n")
    for j, t in enumerate(tq):
        for i, w in enumerate(sp):
            fuel = rows[j][i]
            p = t * w
            if fuel > 0 and p > 0 and w > 90:
                bsfc = fuel / (p / 1000.0) * 3600.0
                bte = p / (fuel * 1e-3 * LHV_EPA)
                f.write("%.1f,%.3f,%.6f,%.2f,%.4f\n" % (w * RADPS_TO_RPM, t, fuel, bsfc, bte))
