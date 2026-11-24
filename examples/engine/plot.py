#!/usr/bin/env python3
"""Plots from the CSV files that examples/engine/dyno.flow writes.

Writes docs/media/engine_torque_power.png, engine_pv.png, engine_crank.png, engine_bsfc_island.png
and engine_part_load.png. Needs matplotlib and numpy.

Usage: python3 examples/engine/plot.py
"""
import csv
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.tri import LinearTriInterpolator, Triangulation

root = os.path.dirname(os.path.abspath(__file__))
data = os.path.join(root, "data")
media = os.path.join(root, "..", "..", "docs", "media")
os.makedirs(media, exist_ok=True)

BLUE = "#2a6fb0"
ORANGE = "#d9822b"
GREY = "#555555"
plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.alpha": 0.25})


def read(name):
    with open(os.path.join(data, name)) as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def lines(name, skip=1):
    with open(os.path.join(data, name)) as f:
        rows = list(csv.reader(f))
    return rows[skip:]


# ---- Torque and power --------------------------------------------------------------------
k = read("wot_model_knock.csv")
m = read("wot_model_mbt.csv")
epa = read("skyactiv_wot_epa.csv")
fig, ax = plt.subplots(1, 2, figsize=(11, 4.2))
ax[0].plot(k["rpm"], k["torque_Nm"], color=BLUE, lw=2, label="model, knock-limited spark")
ax[0].plot(m["rpm"], m["torque_Nm"], color=BLUE, lw=1.2, ls="--", label="model, MBT spark")
ax[0].plot(epa["rpm"][:-1], epa["torque_Nm"][:-1], "o", color=ORANGE, label="EPA dynamometer data")
ax[0].plot([epa["rpm"][-1]], [epa["torque_Nm"][-1]], "s", mfc="none", color=ORANGE, label="EPA point at the rated power")
ax[0].plot([4600], [200], "^", color=GREY, label="published 200 N m at 4600 rpm")
ax[0].set_xlabel("engine speed (rpm)")
ax[0].set_ylabel("brake torque (N m)")
ax[0].set_ylim(0, 230)
ax[0].legend(fontsize=8, loc="lower center")
ax[0].set_title("Full-load torque, 2014 Mazda SKYACTIV-G 2.0 L")
ax[1].plot(k["rpm"], k["power_kW"], color=BLUE, lw=2, label="model, knock-limited spark")
ax[1].plot(m["rpm"], m["power_kW"], color=BLUE, lw=1.2, ls="--", label="model, MBT spark")
ax[1].plot(epa["rpm"], epa["torque_Nm"] * epa["rpm"] * np.pi / 30000.0, "o", color=ORANGE, label="EPA data")
ax[1].plot([6000], [118], "^", color=GREY, label="published 118 kW at 6000 rpm")
ax[1].set_xlabel("engine speed (rpm)")
ax[1].set_ylabel("brake power (kW)")
ax[1].set_title("Full-load power")
ax[1].legend(fontsize=8, loc="upper left")
fig.tight_layout()
fig.savefig(os.path.join(media, "engine_torque_power.png"), dpi=130)
plt.close(fig)

# ---- Pressure-volume ---------------------------------------------------------------------
fig, ax = plt.subplots(1, 2, figsize=(11, 4.2))
for name, col, lab in (("crank_3000_wot.csv", BLUE, "3000 rpm, full load"), ("crank_2000_100Nm.csv", ORANGE, "2000 rpm, 100 N m")):
    c = read(name)
    ax[0].plot(c["vol_cm3"], c["p_bar"], color=col, label=lab)
    ax[1].loglog(c["vol_cm3"], c["p_bar"], color=col, label=lab)
ax[0].set_xlabel("cylinder volume (cm$^3$)")
ax[0].set_ylabel("pressure (bar)")
ax[0].set_title("Cylinder 1 p-V diagram, full 720 degree cycle")
ax[0].legend(fontsize=8)
ax[1].set_xlabel("cylinder volume (cm$^3$)")
ax[1].set_ylabel("pressure (bar)")
ax[1].set_title("Same data, log-log")
fig.tight_layout()
fig.savefig(os.path.join(media, "engine_pv.png"), dpi=130)
plt.close(fig)

# ---- Crank-angle channels ----------------------------------------------------------------
c = read("crank_3000_wot.csv")
th = c["theta_deg"]
order = np.argsort(np.where(th < -180, th + 720, th))
fig, ax = plt.subplots(2, 2, figsize=(11, 6), sharex=False)
t2 = np.where(th < -180, th + 720, th)
idx = np.argsort(t2)
ax[0, 0].plot(t2[idx], c["p_bar"][idx], color=BLUE)
ax[0, 0].set_ylabel("cylinder pressure (bar)")
ax[0, 1].plot(t2[idx], c["t_burned_K"][idx], color=ORANGE, label="burned zone")
ax[0, 1].plot(t2[idx], c["t_unburned_K"][idx], color=BLUE, label="unburned zone")
ax[0, 1].set_ylabel("temperature (K)")
ax[0, 1].legend(fontsize=8)
ax[1, 0].plot(t2[idx], c["hrr_J_per_deg"][idx], color=ORANGE)
ax[1, 0].set_ylabel("heat release rate (J/deg)")
ax2 = ax[1, 0].twinx()
ax2.plot(t2[idx], c["xb"][idx], color=GREY, lw=1)
ax2.set_ylabel("mass fraction burned")
ax2.grid(False)
ax[1, 1].plot(t2[idx], c["torque_gas_Nm"][idx], color=BLUE, label="gas torque, 4 cylinders")
ax[1, 1].plot(t2[idx], c["torque_net_Nm"][idx], color=ORANGE, lw=1, label="net torque on the flywheel")
ax[1, 1].set_ylabel("torque (N m)")
ax[1, 1].legend(fontsize=8)
for a in ax.flat:
    a.set_xlabel("crank angle (deg, 0 = TDC of the firing stroke of cylinder 1, cycle starts at -360)")
    a.xaxis.label.set_size(7)
fig.suptitle("Crank-angle channels, 3000 rpm full load", y=0.995)
fig.tight_layout()
fig.savefig(os.path.join(media, "engine_crank.png"), dpi=130)
plt.close(fig)

# ---- BSFC island map ---------------------------------------------------------------------
rows = lines("engine_map.csv", 2)
hdr = lines("engine_map.csv", 1)[0]
cols = {h: i for i, h in enumerate(hdr)}
rpm = np.array([float(r[cols["rpm"]]) for r in rows])
tq = np.array([float(r[cols["torque_Nm"]]) for r in rows])
bsfc = np.array([float(r[cols["bsfc_gpkWh"]]) for r in rows])
ok = (tq > 5) & (bsfc > 150) & (bsfc < 600)
fuel = read("skyactiv_fuel_map_epa.csv")
levels = [225, 230, 240, 250, 270, 300, 350, 450]
fig, ax = plt.subplots(1, 2, figsize=(12, 4.6), sharey=True)
tri = Triangulation(rpm[ok], tq[ok])
cs = ax[0].tricontourf(tri, bsfc[ok], levels=levels + [600], cmap="viridis_r", extend="neither")
ax[0].tricontour(tri, bsfc[ok], levels=levels, colors="white", linewidths=0.5)
wot = read("wot_model_knock.csv")
ax[0].plot(wot["rpm"], wot["torque_Nm"], color="k", lw=1.5, label="full load")
ax[0].set_title("Model BSFC (g/kWh), iso-octane")
ax[0].set_xlabel("engine speed (rpm)")
ax[0].set_ylabel("brake torque (N m)")
ax[0].set_xlim(1000, 6500)
ax[0].set_ylim(0, 215)
ax[0].legend(fontsize=8, loc="lower right")
fig.colorbar(cs, ax=ax[0], label="BSFC (g/kWh)")
mask = fuel["rpm"] <= 4600
tri2 = Triangulation(fuel["rpm"][mask], fuel["torque_Nm"][mask])
cs2 = ax[1].tricontourf(tri2, fuel["bsfc_g_per_kWh"][mask], levels=levels + [600], cmap="viridis_r", extend="neither")
ax[1].tricontour(tri2, fuel["bsfc_g_per_kWh"][mask], levels=levels, colors="white", linewidths=0.5)
ax[1].plot(epa["rpm"][:-1], epa["torque_Nm"][:-1], color="k", lw=1.5)
ax[1].set_title("EPA measured BSFC (g/kWh), Tier 2 fuel, up to 4500 rpm")
ax[1].set_xlabel("engine speed (rpm)")
ax[1].set_xlim(1000, 6500)
fig.colorbar(cs2, ax=ax[1], label="BSFC (g/kWh)")
fig.tight_layout()
fig.savefig(os.path.join(media, "engine_bsfc_island.png"), dpi=130)
plt.close(fig)

# ---- Part-load brake thermal efficiency against the EPA map ------------------------------
pl = read("part_load_vs_epa.csv")
fr = fuel["rpm"]
ft = fuel["torque_Nm"]
bte_epa = []
for r, t in zip(pl["rpm"], pl["torque_target_Nm"]):
    j = np.argmin(((fr - r) / 100.0) ** 2 + ((ft - t) / 3.0) ** 2)
    bte_epa.append(fuel["bte"][j])
bte_epa = np.array(bte_epa)
labels = ["%d rpm\n%d N m" % (r, t) for r, t in zip(pl["rpm"], pl["torque_target_Nm"])]
x = np.arange(len(labels))
fig, ax = plt.subplots(figsize=(11, 4))
ax.bar(x - 0.27, bte_epa, 0.27, color=ORANGE, label="EPA measured")
ax.bar(x, pl["bte_fixed_ivc"], 0.27, color="#9ab8d6", label="model, intake closing fixed at -133 deg")
ax.bar(x + 0.27, pl["bte"], 0.27, color=BLUE, label="model, intake closing chosen per point")
ax.set_xticks(x)
ax.set_xticklabels(labels, fontsize=7)
ax.set_ylabel("brake thermal efficiency (lower heating value)")
ax.set_ylim(0.15, 0.42)
ax.legend(fontsize=8, loc="lower right")
ax.set_title("Part-load brake thermal efficiency")
fig.tight_layout()
fig.savefig(os.path.join(media, "engine_part_load.png"), dpi=130)
plt.close(fig)
np.savetxt(os.path.join(data, "part_load_epa_bte.csv"), np.column_stack([pl["rpm"], pl["torque_target_Nm"], bte_epa]), delimiter=",", header="rpm,torque_Nm,bte_epa", comments="", fmt="%.4f")
print("plots written")
