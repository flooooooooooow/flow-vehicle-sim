"""Plots for docs/thermal-electric.md from the CSV files in docs/media (written by the Flow examples)."""
import csv, os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

here = os.path.dirname(os.path.abspath(__file__))
media = os.path.join(here, "..", "..", "docs", "media")

def load(name):
    with open(os.path.join(media, name)) as f:
        r = csv.DictReader(f)
        rows = list(r)
    return {k: np.array([float(x[k]) for x in rows]) for k in rows[0]}

# efficiency map
d = load("elec_effmap.csv")
rpm = np.unique(d["rpm"])
fig, ax = plt.subplots(figsize=(7, 4.5))
ok = d["eta"] > 0
sc = ax.tricontourf(d["rpm"][ok], d["torque_Nm"][ok], d["eta"][ok], levels=[0.5, 0.7, 0.8, 0.85, 0.9, 0.92, 0.94, 0.95, 0.96], cmap="viridis", extend="both")
cs = ax.tricontour(d["rpm"][ok], d["torque_Nm"][ok], d["eta"][ok], levels=[0.9, 0.94, 0.95], colors="k", linewidths=0.6)
ax.clabel(cs, fmt="%.2f", fontsize=7)
fig.colorbar(sc, label="drive efficiency")
ax.set_xlabel("speed [rpm]"); ax.set_ylabel("shaft torque [N m]  (negative = regeneration)")
ax.set_title("Drive efficiency map, 350 V DC link")
fig.tight_layout(); fig.savefig(os.path.join(media, "elec_effmap.png"), dpi=130); plt.close(fig)

# warm-up
w = load("thermal_warmup.csv")
fig, ax = plt.subplots(2, 1, figsize=(7, 5), sharex=True)
for k, l in [("t_jacket_C", "coolant (jacket)"), ("t_block_C", "block"), ("t_head_C", "head"), ("t_oil_C", "oil")]:
    ax[0].plot(w["t_s"], w[k], label=l)
ax[0].axhline(82, color="gray", ls=":", lw=0.8); ax[0].set_ylabel("temperature [C]"); ax[0].legend(); ax[0].set_title("Cold start warm-up, 15 kW at 2500 rpm")
ax[1].plot(w["t_s"], w["radiator_duty_kW"], color="tab:orange"); ax[1].set_ylabel("radiator duty [kW]", color="tab:orange")
ax1b = ax[1].twinx(); ax1b.plot(w["t_s"], w["thermostat_lift"], color="tab:blue"); ax1b.set_ylabel("thermostat lift", color="tab:blue")
ax[1].set_xlabel("time [s]")
fig.tight_layout(); fig.savefig(os.path.join(media, "thermal_warmup.png"), dpi=130); plt.close(fig)

# cycle
c = load("elec_cycle.csv")
fig, ax = plt.subplots(3, 1, figsize=(8, 7), sharex=True)
ax[0].plot(c["t_s"], c["v_kmh"]); ax[0].set_ylabel("speed [km/h]"); ax[0].set_title("WLTC-like cycle, 23 C")
ax[1].plot(c["t_s"], c["v_pack_V"], color="tab:green"); ax[1].set_ylabel("pack voltage [V]")
ax1b = ax[1].twinx(); ax1b.plot(c["t_s"], c["i_pack_A"], color="tab:red", lw=0.6); ax1b.set_ylabel("pack current [A]")
for k, l in [("t_cell_max_C", "cell module max"), ("t_coolant_C", "coolant"), ("t_winding_C", "winding"), ("t_inverter_C", "inverter")]:
    ax[2].plot(c["t_s"], c[k], label=l)
ax[2].set_ylabel("temperature [C]"); ax[2].set_xlabel("time [s]"); ax[2].legend()
fig.tight_layout(); fig.savefig(os.path.join(media, "elec_cycle.png"), dpi=130); plt.close(fig)

# brake
b = load("thermal_brake.csv")
fig, ax = plt.subplots(1, 2, figsize=(10, 4))
for s, a in [(1, ax[0]), (2, ax[1])]:
    m = b["scenario"] == s
    a.plot(b["t_s"][m], b["disc_C"][m], label="disc"); a.plot(b["t_s"][m], b["pad_C"][m], label="pad", lw=0.8)
    a.set_xlabel("time [s]"); a.set_ylabel("temperature [C]"); a.legend()
    a2 = a.twinx(); a2.plot(b["t_s"][m], b["fade_factor"][m], color="tab:red", lw=0.8); a2.set_ylabel("fade factor", color="tab:red"); a2.set_ylim(0.5, 1.05)
ax[0].set_title("Single stop from 100 km/h"); ax[1].set_title("Ten stops 120 to 30 km/h")
fig.tight_layout(); fig.savefig(os.path.join(media, "thermal_brake.png"), dpi=130); plt.close(fig)
