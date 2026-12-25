"""Draw the book's figures from the CSV files the C++ demos write into code/out/ (run_all.sh calls this).

    python plot_figures.py        # needs numpy + matplotlib
"""
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.environ.get("MC_OUT", os.path.join(HERE, "out"))
FIG = os.path.join(os.path.dirname(HERE), "figures")
BLUE, ORANGE, INK, MUTED, GRID = "#257de0", "#f47230", "#1f1f1f", "#707070", "#e7e7e7"
plt.rcParams.update({"axes.edgecolor": MUTED, "axes.labelcolor": INK, "xtick.color": MUTED, "ytick.color": MUTED,
                     "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8, "axes.spines.top": False,
                     "axes.spines.right": False, "lines.linewidth": 2, "font.size": 10, "legend.frameon": False})


def load(name):
    path = os.path.join(OUT, name)
    return np.genfromtxt(path, delimiter=",", names=True) if os.path.exists(path) else None


def save(fig, name):
    os.makedirs(FIG, exist_ok=True)
    fig.savefig(os.path.join(FIG, name), dpi=130, bbox_inches="tight")
    plt.close(fig)
    print("figures/" + name)


d = load("cspace.csv")
if d is not None:
    n = int(round(np.sqrt(len(d))))
    grid = d["collision"].reshape(n, n).T
    fig, ax = plt.subplots(figsize=(4.4, 4))
    ax.imshow(grid, origin="lower", extent=[-np.pi, np.pi, -np.pi, np.pi], cmap="Greys", vmin=0, vmax=1.6)
    ax.grid(False)
    ax.set_xlabel("q1 (rad)"); ax.set_ylabel("q2 (rad)")
    ax.set_title("C-space of a 2-link arm; grey: collision", color=INK)
    save(fig, "cspace.png")

d = load("manipulability.csv")
if d is not None:
    fig, ax = plt.subplots(figsize=(5, 2.8))
    ax.plot(np.degrees(d["q2"]), d["w"], color=BLUE)
    ax.set_xlabel("elbow angle q2 (deg)"); ax.set_ylabel("manipulability")
    ax.set_title("2-link arm, l1 = 1.0 m, l2 = 0.8 m", color=INK)
    save(fig, "manipulability.png")

a, b = load("lipm_preview.csv"), load("lipm_nopreview.csv")
if a is not None and b is not None:
    fig, ax = plt.subplots(figsize=(7, 3.2))
    ax.fill_between(a["t"], a["lo"], a["hi"], color="#d9d9d9", step="mid", lw=0, label="support (feet)")
    ax.plot(a["t"], a["zmp"], color=BLUE, label="ZMP, preview control")
    ax.plot(b["t"], b["zmp"], color=ORANGE, label="ZMP, no preview")
    ax.plot(a["t"], a["com"], color=INK, lw=1.2, ls="--", label="CoM, preview control")
    ax.set_xlabel("time (s)"); ax.set_ylabel("forward position (m)")
    ax.legend(loc="upper left", ncol=2)
    save(fig, "lipm.png")

d = load("topp.csv")
if d is not None:
    fig, ax = plt.subplots(figsize=(6, 3))
    ax.plot(d["s"], d["sdot_max"], color=MUTED, lw=1.2, label="limit curve")
    ax.plot(d["s"], d["sdot"], color=BLUE, label="time-optimal")
    ax.set_ylim(0, 1.15 * d["sdot"].max())
    ax.set_xlabel("path parameter s"); ax.set_ylabel("path speed ds/dt (1/s)")
    ax.legend(loc="lower center", ncol=2)
    save(fig, "topp.png")
