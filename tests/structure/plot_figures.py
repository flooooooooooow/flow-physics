"""Structure figures from the CSV files written by struct_figdata.flow and the benchmarks.
Run from the repository root: python3 tests/structure/plot_figures.py
Writes PNG files to docs/media."""
import csv
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

D = "tests/structure/data/"
A = "examples/aero/data/"
OUT = "docs/media/"
os.makedirs(OUT, exist_ok=True)
plt.rcParams.update({"font.size": 9, "axes.grid": True, "grid.alpha": 0.3, "figure.dpi": 130})


def num(v):
    try:
        return float(v)
    except ValueError:
        return v


def load(path):
    with open(path) as f:
        return [{k: num(v) for k, v in r.items()} for r in csv.DictReader(f)]


m = load(D + "struct_fig_modes.csv")
fig, ax = plt.subplots(1, 3, figsize=(10, 3))
for q in (1, 2, 3):
    ax[q - 1].plot([r["x"] for r in m], [r["mode%d_exact" % q] for r in m], "-", color="k", label="exact")
    ax[q - 1].plot([r["x"] for r in m], [r["mode%d_fe" % q] for r in m], "o", ms=3, label="FE, 40 elements")
    ax[q - 1].set_title("Cantilever mode %d, %.1f Hz" % (q, m[0]["hz%d" % q]))
    ax[q - 1].set_xlabel("x / L")
    ax[q - 1].set_ylabel("shape, tip = 1")
ax[0].legend(fontsize=7)
fig.tight_layout()
fig.savefig(OUT + "struct_mode_shapes.png")
plt.close(fig)

nodes = load(D + "struct_fig_chassis_nodes.csv")
elems = load(D + "struct_fig_chassis_elems.csv")
scale = 12.0
fig, ax = plt.subplots(1, 2, figsize=(10, 3.6))
for view, (ix, iz, ttl) in enumerate(((0, 2, "side view (x, z)"), (1, 2, "front view (y, z)"))):
    keys = ("x", "y", "z")
    dk = ("ux", "uy", "uz")
    for e in elems:
        i, j = int(e["i"]), int(e["j"])
        ax[view].plot([nodes[i][keys[ix]], nodes[j][keys[ix]]], [nodes[i][keys[iz]], nodes[j][keys[iz]]], "-", color="0.7", lw=0.8)
        ax[view].plot([nodes[i][keys[ix]] + scale * nodes[i][dk[ix]], nodes[j][keys[ix]] + scale * nodes[j][dk[ix]]], [nodes[i][keys[iz]] + scale * nodes[i][dk[iz]], nodes[j][keys[iz]] + scale * nodes[j][dk[iz]]], "-", color="C3", lw=1.0)
    ax[view].set_title("Chassis torsion test, " + ttl + ", displacement x%d" % scale)
    ax[view].set_aspect("equal")
    ax[view].set_xlabel(keys[ix] + " (m)")
    ax[view].set_ylabel("z (m)")
fig.tight_layout()
fig.savefig(OUT + "struct_chassis_twist.png")
plt.close(fig)

lt = load(D + "struct_fig_load_transfer.csv")
tube = load(D + "struct_fig_tube_sweep.csv")
fig, ax = plt.subplots(1, 3, figsize=(11, 3.3))
ax[0].semilogx([r["kc_over_kt"] for r in lt], [r["lltd_front"] for r in lt], "-o", ms=3)
ax[0].set_xlabel("chassis stiffness / frame stiffness K_c / K_t")
ax[0].set_ylabel("front share of load transfer")
ax[0].set_title("Load transfer distribution (Kf 90, Kr 60 kN m/rad)")
ax[1].semilogx([r["kc_over_kt"] for r in lt], [r["shift_front_N"] for r in lt], "-o", ms=3)
ax[1].set_xlabel("K_c / K_t")
ax[1].set_ylabel("front load transfer shift vs rigid chassis (N)")
ax[1].set_title("Shift at the front axle")
ax[2].plot([r["tube_d_mm"] for r in tube], [r["kt_kNm_per_deg"] for r in tube], "-o", ms=4)
ax[2].set_xlabel("tube outside diameter (mm), wall 2 mm")
ax[2].set_ylabel("torsional stiffness (kN m/deg)")
ax[2].set_title("Tube frame torsional stiffness")
fig.tight_layout()
fig.savefig(OUT + "struct_load_transfer_stiffness.png")
plt.close(fig)

b = load(A + "aero_bench.csv")
sb = load(D + "struct_bench.csv")
fig, ax = plt.subplots(1, 2, figsize=(9, 3.4))
for case in sorted(set(r["case"] for r in b)):
    rr = [r for r in b if r["case"] == case]
    ax[0].loglog([r["unknowns"] for r in rr], [r["seconds"] for r in rr], "-o", ms=4, label=case)
ax[0].set_xlabel("unknowns (panels)")
ax[0].set_ylabel("CPU seconds")
ax[0].set_title("Aerodynamic solvers")
ax[0].legend(fontsize=6)
for case in sorted(set(r["case"] for r in sb)):
    rr = [r for r in sb if r["case"] == case]
    ax[1].loglog([r["free_dofs"] for r in rr], [r["seconds"] for r in rr], "-o", ms=4, label=case)
ax[1].set_xlabel("free degrees of freedom")
ax[1].set_ylabel("CPU seconds")
ax[1].set_title("Structural solvers (banded)")
ax[1].legend(fontsize=6)
fig.tight_layout()
fig.savefig(OUT + "aero_struct_benchmarks.png")
plt.close(fig)
print("wrote structure figures")
