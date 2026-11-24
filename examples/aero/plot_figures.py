"""Aerodynamics figures from the CSV files written by aero_figdata.flow and the table generator.
Run from the repository root: python3 examples/aero/plot_figures.py
Writes PNG files to docs/media."""
import csv
import math
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

D = "examples/aero/data/"
OUT = "docs/media/"
os.makedirs(OUT, exist_ok=True)
plt.rcParams.update({"font.size": 9, "axes.grid": True, "grid.alpha": 0.3, "figure.dpi": 130})


def load(name):
    with open(D + name) as f:
        return [{k: float(v) for k, v in r.items()} for r in csv.DictReader(f)]


# lift curve
rows = load("aero_fig_liftcurve.csv")
fig, ax = plt.subplots(1, 2, figsize=(9, 3.6))
for ar, c in ((4.0, "C0"), (8.0, "C1"), (12.0, "C2")):
    r = [x for x in rows if x["ar"] == ar]
    ax[0].plot([x["alpha_deg"] for x in r], [x["cl_vlm"] for x in r], "o", color=c, ms=4, label="VLM AR %g" % ar)
    ax[0].plot([x["alpha_deg"] for x in r], [x["cl_llt"] for x in r], "-", color=c, lw=1, label="lifting line AR %g" % ar)
ax[0].set_xlabel("angle of attack (deg)")
ax[0].set_ylabel("CL")
ax[0].set_title("Rectangular wing lift curve")
ax[0].legend(fontsize=7)
pol = load("aero_fig_polar.csv")
ax[1].plot([x["cl"] for x in pol], [x["cdi_rect_vlm"] for x in pol], "o", ms=4, label="VLM rectangular, Trefftz")
ax[1].plot([x["cl"] for x in pol], [x["cdi_rect_theory"] for x in pol], "-", label="CL^2/(pi e AR), e from lifting line")
ax[1].plot([x["cl"] for x in pol], [x["cdi_ellipse_vlm"] for x in pol], "s", ms=4, label="VLM elliptic, Trefftz")
ax[1].plot([x["cl"] for x in pol], [x["cdi_ellipse_theory"] for x in pol], "--", label="CL^2/(pi AR)")
ax[1].set_xlabel("CL")
ax[1].set_ylabel("induced drag coefficient")
ax[1].set_title("Induced drag polar, AR 8")
ax[1].legend(fontsize=7)
fig.tight_layout()
fig.savefig(OUT + "aero_liftcurve_polar.png")
plt.close(fig)

# Cp distributions
fig, ax = plt.subplots(1, 3, figsize=(11, 3.4))
s = load("aero_fig_cp_sphere.csv")
xs = sorted(s, key=lambda r: r["cos_theta"])
ax[0].plot([r["cos_theta"] for r in xs], [r["cp_exact"] for r in xs], "-", color="k", label="1 - 9/4 sin^2")
ax[0].plot([r["cos_theta"] for r in xs], [r["cp_panel"] for r in xs], ".", ms=3, label="panel method")
ax[0].set_xlabel("cos(theta) from the free stream axis")
ax[0].set_ylabel("Cp")
ax[0].set_title("Sphere, 2048 panels")
ax[0].legend(fontsize=7)
c = load("aero_fig_cp_cylinder.csv")
c = sorted(c, key=lambda r: r["angle_deg"])
ax[1].plot([r["angle_deg"] for r in c], [r["cp_exact"] for r in c], "-", color="k", label="1 - 4 sin^2")
ax[1].plot([r["angle_deg"] for r in c], [r["cp_panel"] for r in c], ".", ms=4, label="panel method")
ax[1].set_xlabel("angle from the front stagnation point (deg)")
ax[1].set_ylabel("Cp")
ax[1].set_title("Circular cylinder, mid span, L/D 16")
ax[1].legend(fontsize=7)
w = load("aero_fig_cp_wing.csv")
up = sorted([r for r in w if r["upper"] == 1.0], key=lambda r: r["x_over_c"])
lo = sorted([r for r in w if r["upper"] == 0.0], key=lambda r: r["x_over_c"])
ax[2].plot([r["x_over_c"] for r in up], [r["cp"] for r in up], "o-", ms=3, label="upper")
ax[2].plot([r["x_over_c"] for r in lo], [r["cp"] for r in lo], "s-", ms=3, label="lower")
ax[2].invert_yaxis()
ax[2].set_xlabel("x/c (chord axis, wing pitched 5 deg)")
ax[2].set_ylabel("Cp")
ax[2].set_title("NACA 0012 wing AR 6, mid span, 5 deg")
ax[2].legend(fontsize=7)
fig.tight_layout()
fig.savefig(OUT + "aero_cp_distributions.png")
plt.close(fig)

# ground effect
g = load("aero_fig_ground.csv")
iw = load("aero_fig_invwing.csv")
fig, ax = plt.subplots(1, 2, figsize=(9, 3.6))
ax[0].plot([r["h_over_b"] for r in g], [r["cdi_ratio_vlm"] for r in g], "o", ms=4, label="VLM with images")
ax[0].plot([r["h_over_b"] for r in g], [r["cdi_ratio_quadrature"] for r in g], "-", label="elliptic loading quadrature")
ax[0].plot([r["h_over_b"] for r in g], [r["wieselsberger"] for r in g], "--", label="(16h/b)^2/(1+(16h/b)^2)")
ax[0].set_xlabel("height over span h/b")
ax[0].set_ylabel("induced drag ratio at equal CL")
ax[0].set_title("Induced drag in ground effect (elliptic AR 6)")
ax[0].legend(fontsize=7)
ax[1].plot([r["h_over_c"] for r in iw], [r["downforce_cl"] for r in iw], "o-", ms=4)
ax[1].set_xlabel("ride height over chord h/c")
ax[1].set_ylabel("downforce coefficient -CL")
ax[1].set_title("Inverted NACA 4412-like wing AR 4, panel method")
fig.tight_layout()
fig.savefig(OUT + "aero_ground_effect.png")
plt.close(fig)

# vehicle curves
v = load("aero_fig_vehicle.csv")
y = load("aero_fig_yaw.csv")
names = {0: "saloon", 1: "sports car", 2: "downforce car"}
fig, ax = plt.subplots(1, 4, figsize=(13, 3.4))
for car in (0, 1, 2):
    r = [x for x in v if x["car"] == car]
    ax[0].plot([x["h_m"] * 1000 for x in r], [x["cda_m2"] for x in r], "-o", ms=3, label=names[car])
    ax[1].plot([x["h_m"] * 1000 for x in r], [x["cla_m2"] for x in r], "-o", ms=3, label=names[car])
    ry = [x for x in y if x["car"] == car]
    ax[2].plot([x["yaw_deg"] for x in ry], [x["cya_m2"] for x in ry], "-o", ms=3, label=names[car])
    ax[3].plot([x["yaw_deg"] for x in ry], [x["cda_m2"] for x in ry], "-o", ms=3, label=names[car])
for a, t, yl, xl in zip(ax, ("Drag area vs ride height", "Lift area vs ride height", "Side force area vs yaw", "Drag area vs yaw"), ("CdA (m^2)", "ClA (m^2, negative is downforce)", "CyA (m^2)", "CdA (m^2)"), ("ride height (mm)", "ride height (mm)", "yaw (deg)", "yaw (deg)")):
    a.set_title(t)
    a.set_ylabel(yl)
    a.set_xlabel(xl)
ax[0].legend(fontsize=7)
fig.tight_layout()
fig.savefig(OUT + "aero_vehicle_curves.png")
plt.close(fig)

# convergence and benchmark panel are plotted by plot_struct_figures.py for the structure side
print("wrote aerodynamics figures")
