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
    return np.genfromtxt(path, delimiter=",", names=True, dtype=None, encoding="utf-8") if os.path.exists(path) else None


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

# ---------------------------------------------------------------- benchmark figures (../benchmark/REPORT.md)
d = load("bench_tail.csv")
if d is not None:
    fig, ax = plt.subplots(figsize=(6, 3.2))
    names = [str(n) for n in d["planner"]]
    for planner, color in (("RRT", ORANGE), ("RRT-Connect", BLUE)):
        sel = np.array([n == planner for n in names])
        t = np.where(d["solved"][sel] > 0, d["ms"][sel], np.inf)
        t = np.sort(t)
        frac = np.arange(1, len(t) + 1) / len(t)
        ok = np.isfinite(t)
        ax.step(t[ok], frac[ok], where="post", color=color, label=planner)
    ax.set_xscale("log")
    ax.set_xlabel("planning time (ms, log)"); ax.set_ylabel("fraction of queries solved")
    ax.legend(loc="lower right")
    save(fig, "bench_tail_cdf.png")

d = load("bench_edge_check.csv")
if d is not None:
    fig, ax = plt.subplots(figsize=(6.5, 3.2))
    configs = [(0.05, 0), (0.02, 0), (0.01, 0), (0.005, 0), (0.05, 0.01), (0.05, 0.02)]
    labels = ["0.05", "0.02", "0.01", "0.005", "0.05\n+1 cm", "0.05\n+2 cm"]
    thick = sorted(set(d["thickness_m"]))
    w = 0.26
    shades = ["#84b9f3", "#257de0", "#0f4a96"]
    for j, th in enumerate(thick):
        vals = []
        for step, pad in configs:
            sel = (d["thickness_m"] == th) & (np.isclose(d["step_rad"], step)) & (np.isclose(d["pad_m"], pad)) & (d["solved"] > 0)
            vals.append(100 * d["invalid"][sel].mean() if sel.any() else np.nan)
        ax.bar(np.arange(len(configs)) + (j - 1) * w, vals, w - 0.03, color=shades[j], label=f"{100 * th:.0f} cm shelf")
    ax.set_xticks(np.arange(len(configs)), labels)
    ax.set_xlabel("edge check step (rad), last two with obstacle padding"); ax.set_ylabel("paths in collision (%)")
    ax.legend(loc="upper right")
    save(fig, "bench_edge_check.png")

# chapter 28: Go2 footholds across the gap
st, fs, wk = load("dog_stones.csv"), load("dog_steps.csv"), load("dog_walk.csv")
if st is not None and fs is not None and wk is not None:
    fig, ax = plt.subplots(figsize=(8, 2.8))
    ax.axvspan(st["gap0"][0], st["gap1"][0], color="#f2f2f2", zorder=0)
    ax.text(0.5 * (st["gap0"][0] + st["gap1"][0]), 0.27, "gap (no ground)", ha="center", color=MUTED, fontsize=9)
    for s in st:
        ax.add_patch(plt.Rectangle((s["x"] - s["half"], s["y"] - s["half"]), 2 * s["half"], 2 * s["half"],
                                   facecolor="#d9d9d9", edgecolor=MUTED, linewidth=0.8, zorder=1))
    names = ["FL", "FR", "RL", "RR"]
    for leg, col, mk in [(0, BLUE, "o"), (1, ORANGE, "o"), (2, BLUE, "s"), (3, ORANGE, "s")]:
        m = fs["leg"] == leg
        ax.plot(fs["x"][m], fs["y"][m], mk, color=col, markersize=5, markerfacecolor="white" if leg >= 2 else col,
                label=names[leg], zorder=3)
    ax.plot(wk["com_x"], wk["com_y"], color=INK, linewidth=1.2, label="CoM", zorder=2)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_ylim(-0.3, 0.32)
    ax.legend(ncol=5, loc="lower center", bbox_to_anchor=(0.5, 1.0), fontsize=9)
    save(fig, "dog_stepping_stones.png")

# chapter 29: G1 footsteps and the full-model ZMP before and after the two-stage correction
hs, z1, z3 = load("humanoid_steps.csv"), load("humanoid_zmp_pass1.csv"), load("humanoid_zmp_pass3.csv")
if hs is not None and z1 is not None and z3 is not None:
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(10, 3.6), gridspec_kw={"width_ratios": [1.3, 1]})
    ax.add_patch(plt.Rectangle((0.55, -0.40), 0.40, 0.52, facecolor="#d9d9d9", edgecolor=MUTED, linewidth=0.8))
    for h in hs:
        c, s_ = np.cos(h["th"]), np.sin(h["th"])
        pts = np.array([[-0.05, -0.025], [0.12, -0.025], [0.12, 0.025], [-0.05, 0.025], [-0.05, -0.025]])
        w = np.c_[h["x"] + c * pts[:, 0] - s_ * pts[:, 1], h["y"] + s_ * pts[:, 0] + c * pts[:, 1]]
        ax.plot(w[:, 0], w[:, 1], color=BLUE if h["side"] > 0 else ORANGE, linewidth=1.2)
    ax.plot(z1["mb_x"], z1["mb_y"], color=MUTED, linewidth=1, label="full-model ZMP, LIPM plan")
    ax.plot(z3["mb_x"], z3["mb_y"], color=INK, linewidth=1.2, label="after 2 corrections")
    ax.plot(1.6, 0.0, "x", color=INK)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.legend(loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=2, fontsize=9)
    bx.plot(z1["t"], 1e3 * z1["margin_mb"], color=MUTED, linewidth=1, label="LIPM plan")
    bx.plot(z3["t"], 1e3 * z3["margin_mb"], color=INK, linewidth=1.2, label="after 2 corrections")
    bx.axhline(0, color=ORANGE, linewidth=1)
    bx.text(z1["t"][-1], 2, "edge of the feet", ha="right", va="bottom", color=ORANGE, fontsize=9)
    bx.set_xlabel("time (s)")
    bx.set_ylabel("ZMP margin to the support polygon (mm)")
    bx.legend(loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=2, fontsize=9)
    save(fig, "humanoid_zmp.png")
