"""
All result figures, made from results/results.csv (no simulation here).

Run:  python figures.py        -> saves PNGs into figures/

Colors: one fixed color per controller in every figure (categorical slots 1-4 of the
reference palette). Scatter plots show at most 3 controllers, the set that stays
distinguishable for color-blind readers when points overlap.
Ordered things (stiffness, correction level) use a single-hue light->dark ramp instead.
"""
import os

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

import parameters as P

RESULTS = "results/results.csv"
OUT_DIR = "figures"

CONTROLLERS = ["open loop (rigid)", "open loop (100 g)", "oracle", "closed loop"]
COLOR = {"open loop (rigid)": "#257de0", "oracle": "#f47230", "closed loop": "#00b894",
         "open loop (100 g)": "#f2a600"}                          # categorical slots 1-4
MARKER = {"open loop (rigid)": "o", "open loop (100 g)": "D", "oracle": "s",
          "closed loop": "^"}                                     # second cue besides color
SCATTER_CONTROLLERS = ["open loop (rigid)", "oracle", "closed loop"]  # max 3 hues in a scatter
BLUE_RAMP = ["#84b9f3", "#257de0", "#0f4a96"]                     # ordinal: light -> dark
ORANGE_RAMP = ["#f9c4a3", "#f47230", "#a9461a"]
TEXT, TEXT_2, GRID = "#191919", "#666666", "#e6e6e6"

K_MAIN = P.true_lock_stiffness
PAYLOAD_MAX = 1000 * max(P.payload_sweep)

plt.rcParams.update({
    "font.size": 10, "axes.titlesize": 11, "axes.labelsize": 10,
    "axes.edgecolor": TEXT_2, "axes.labelcolor": TEXT, "xtick.color": TEXT_2, "ytick.color": TEXT_2,
    "axes.spines.top": False, "axes.spines.right": False,
    "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8,
    "lines.linewidth": 2.0, "lines.markersize": 6,
    "legend.frameon": False, "savefig.dpi": 200, "savefig.bbox": "tight",
})


def save(fig, name):
    os.makedirs(OUT_DIR, exist_ok=True)
    path = os.path.join(OUT_DIR, name)
    fig.savefig(path)
    plt.close(fig)
    print("saved", path)


def error_vs_payload(ax, df, stiffness, label_lines=True):
    """Mean error vs payload, one line per controller. Thin bars: 10-90% range of single
    runs (nudged sideways per controller so they don't overlap)."""
    sub = df[df.stiffness == stiffness]
    payloads = sorted(sub.payload_g.unique())
    nudge = {"open loop (rigid)": -6, "open loop (100 g)": -2, "oracle": 2, "closed loop": 6}  # [g]
    for c in CONTROLLERS:
        g = sub[sub.controller == c].groupby("payload_g").error_mm
        x, mean = g.mean().index.values, g.mean().values
        lo, hi = g.quantile(0.1).values, g.quantile(0.9).values
        ax.vlines(x + nudge[c], lo, hi, color=COLOR[c], linewidth=1.2, alpha=0.6)
        ax.plot(x, mean, color=COLOR[c], marker=MARKER[c], label=c, zorder=3)
        if label_lines:                                       # direct label at the line end
            ax.annotate(c, (x[-1], mean[-1]), xytext=(10, 0), textcoords="offset points",
                        va="center", color=TEXT, fontsize=9)
    ax.set_xticks(payloads)
    ax.set_xlabel("true payload [g]")
    ax.set_ylim(bottom=0)


# ------------------------------------------------------------------ figure 1
def fig1(df):
    fig, ax = plt.subplots(figsize=(6.5, 4))
    error_vs_payload(ax, df, K_MAIN)
    ax.set_ylabel("final ee error [mm]")
    ax.set_title(f"Positioning error vs payload (lock stiffness k = {K_MAIN:g} N·m/rad)", loc="left")
    ax.set_xlim(-15, PAYLOAD_MAX * 1.42)                     # room for direct labels
    ax.legend(loc="upper left")
    ax.axvline(1000 * P.nominal_payload, color=TEXT_2, lw=1, ls=":")
    ax.annotate("nominal\n100 g", (1000 * P.nominal_payload, 0.6 * ax.get_ylim()[1]), xytext=(4, 0),
                textcoords="offset points", fontsize=8, color=TEXT_2, va="center")
    ax.text(0, -0.2, "Lines: mean over 5 targets x 20 runs.  Thin bars: 10th-90th percentile of single runs.",
            transform=ax.transAxes, fontsize=8, color=TEXT_2)
    save(fig, "fig1_error_vs_payload.png")


# ------------------------------------------------------------------ figure 1, slide version
def fig1_slide(df):
    """Same data as fig1, for projection: means only, larger text, legend in one row on top."""
    sub = df[df.stiffness == K_MAIN]
    with plt.rc_context({"font.size": 14, "axes.titlesize": 16, "axes.labelsize": 15,
                         "xtick.labelsize": 13, "ytick.labelsize": 13, "lines.linewidth": 3,
                         "lines.markersize": 9}):
        fig, ax = plt.subplots(figsize=(10, 5.4))
        for c in CONTROLLERS:
            g = sub[sub.controller == c].groupby("payload_g").error_mm.mean()
            ax.plot(g.index, g.values, color=COLOR[c], marker=MARKER[c], label=c, zorder=3)
            ax.annotate(c, (g.index[-1], g.values[-1]), xytext=(12, 0), textcoords="offset points",
                        va="center", color=TEXT, fontsize=13)
        ax.axvline(1000 * P.nominal_payload, color=TEXT_2, lw=1.2, ls=":")
        ax.annotate("nominal\n100 g", (1000 * P.nominal_payload, 4.6), xytext=(6, 0),
                    textcoords="offset points", fontsize=11, color=TEXT_2, va="center")
        ax.set_xticks(sorted(sub.payload_g.unique()))
        ax.set_xlim(-10, PAYLOAD_MAX * 1.42)
        ax.set_ylim(0, 5)
        ax.set_xlabel("true payload [g]")
        ax.set_ylabel("mean final ee error [mm]")
        # no chart title: the slide title carries it (k is stated in the corner)
        ax.text(0.99, 0.98, f"lock stiffness k = {K_MAIN:g} N·m/rad", transform=ax.transAxes,
                ha="right", va="top", fontsize=11, color=TEXT_2)
        ax.legend(loc="lower left", bbox_to_anchor=(0, 1.0), ncol=4, fontsize=12,
                  handlelength=1.6, columnspacing=1.2)
        save(fig, "fig1_error_vs_payload_slide.png")


# ------------------------------------------------------------------ figure 2
def fig2(df):
    stiffnesses = sorted(df.stiffness.unique())
    fig, axes = plt.subplots(1, len(stiffnesses), figsize=(12, 4), sharey=True)
    for ax, k in zip(axes, stiffnesses):
        error_vs_payload(ax, df, k, label_lines=False)
        ax.set_title(f"k = {k:g} N·m/rad" + ("  (soft)" if k == min(stiffnesses) else
                                              "  (stiff)" if k == max(stiffnesses) else "  (medium)"),
                     loc="left")
    axes[0].set_ylabel("final ee error [mm]")
    axes[0].legend(loc="upper left")
    fig.suptitle("Stiffness sensitivity",
                 x=0.01, ha="left", fontsize=12, color=TEXT)
    fig.tight_layout()
    save(fig, "fig2_stiffness_sensitivity.png")


# ------------------------------------------------------------------ figure 3
def fig3(df):
    sub = df[(df.stiffness == K_MAIN) & (df.payload_g == PAYLOAD_MAX)]
    means = sub.groupby(["target", "controller"]).error_mm.mean().unstack()[CONTROLLERS]
    targets = list(P.targets)
    tilt = {}                                                  # link-3 tilt of each planned pose
    from planner import Planner
    planner = Planner()
    for name in targets:
        tilt[name] = np.rad2deg(abs(np.sum(planner.ik(P.targets[name]))))

    fig, ax = plt.subplots(figsize=(8.5, 4))
    width = 0.2
    x = np.arange(len(targets))
    for i, c in enumerate(CONTROLLERS):
        ax.bar(x + (i - 1.5) * width, means.loc[targets, c], width=width - 0.03,
               color=COLOR[c], label=c)
    ax.set_xticks(x, [f"{t}\n(tilt {tilt[t]:.0f}°)" for t in targets])
    ax.set_ylabel("mean final ee error [mm]")
    ax.set_title(f"Error by target  (payload {PAYLOAD_MAX:.0f} g, k = {K_MAIN:g} N·m/rad)", loc="left")
    ax.grid(axis="x", visible=False)
    ax.legend(loc="upper left")
    save(fig, "fig3_error_by_target.png")


# ------------------------------------------------------------------ figure 4
def fig4(df):
    cl = df[df.controller == "closed loop"]
    stiffnesses = sorted(cl.stiffness.unique())
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4), gridspec_kw={"width_ratios": [1.4, 1]})

    # (a) extra lock cycles vs payload, one line per stiffness (ordinal -> one-hue ramp)
    for k, color in zip(stiffnesses, BLUE_RAMP[::-1]):         # softest = darkest
        g = cl[cl.stiffness == k].groupby("payload_g").extra_locks.mean()
        ax1.plot(g.index, g.values, color=color, marker="o", label=f"k = {k:g}")
        ax1.annotate(f"k = {k:g}", (g.index[-1], g.values[-1]), xytext=(6, 0),
                     textcoords="offset points", va="center", fontsize=9, color=TEXT)
    ax1.set_xlim(right=PAYLOAD_MAX * 1.18)
    ax1.set_ylim(bottom=0)
    ax1.set_xlabel("true payload [g]")
    ax1.set_ylabel("extra lock cycles per target (mean)")
    ax1.set_title("(a) Cost of feedback: extra lock cycles", loc="left")
    ax1.legend(title="stiffness [N·m/rad]", loc="upper left")

    # (b) how often each correction level is used, per stiffness (stacked, ordinal by cost)
    levels = ["n_L0", "n_L1", "n_L2"]
    names = {"n_L0": "L0  rotate only (0 locks)", "n_L1": "L1  re-lock joint 2 (1 lock)",
             "n_L2": "L2  full restart (2 locks)"}
    means = cl.groupby("stiffness")[levels].mean()
    bottom = np.zeros(len(stiffnesses))
    xpos = np.arange(len(stiffnesses))
    for lvl, color in zip(levels, ORANGE_RAMP):
        ax2.bar(xpos, means[lvl].values, bottom=bottom, color=color, width=0.55,
                edgecolor="white", linewidth=1.5, label=names[lvl])
        bottom += means[lvl].values
    ax2.set_xticks(xpos, [f"k = {k:g}" for k in stiffnesses])
    ax2.set_ylabel("corrections per target (mean)")
    ax2.set_title("(b) Which corrections are used", loc="left")
    ax2.grid(axis="x", visible=False)
    ax2.legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    save(fig, "fig4_correction_cost.png")


# ------------------------------------------------------------------ figure 5
def fig5(df, target="D"):
    sub = df[(df.stiffness == K_MAIN) & (df.payload_g == PAYLOAD_MAX) & (df.target == target)]
    tx, ty = P.targets[target]
    fig, ax = plt.subplots(figsize=(5.5, 5))
    for c in SCATTER_CONTROLLERS:
        s = sub[sub.controller == c]
        ax.scatter(1000 * (s.final_x - tx), 1000 * (s.final_y - ty), s=40, color=COLOR[c],
                   marker=MARKER[c], edgecolor="white", linewidth=0.8, label=c, zorder=3)
    tol = 1000 * P.cl_tolerance
    ax.add_patch(plt.Circle((0, 0), tol, fill=False, ls="--", color=TEXT_2, lw=1))
    ax.annotate(f"{tol:g} mm tolerance", (tol * 0.71, tol * 0.71), xytext=(8, 8),
                textcoords="offset points", fontsize=8, color=TEXT_2)
    ax.plot(0, 0, marker="+", color=TEXT, markersize=14, mew=2, zorder=4)
    ax.annotate("target", (0, 0), xytext=(8, -12), textcoords="offset points", fontsize=9, color=TEXT)
    ax.set_aspect("equal")
    ax.set_xlabel("x offset from target [mm]")
    ax.set_ylabel("y offset from target [mm]")
    ax.set_title(f"End effector final positions", loc="left")
    ax.legend(loc="best", fontsize=9)
    ax.text(0, -0.2, f"Target {target}, {PAYLOAD_MAX:.0f} g,\n"
                 f"k = {K_MAIN:g} N·m/rad, {P.n_seeds} runs each",
                transform=ax.transAxes, fontsize=8, color=TEXT_2)
    save(fig, f"fig5_final_positions_target_{target}.png")


# ------------------------------------------------------------------ figure 6
def fig6(df):
    cl = df[(df.controller == "closed loop") & (df.stiffness == K_MAIN)]
    fig, ax = plt.subplots(figsize=(5.5, 5))
    ok = cl.converged.astype(bool)
    ax.scatter(cl.measured_error_mm[ok], cl.error_mm[ok], s=14, color=COLOR["closed loop"],
               alpha=0.6, edgecolor="none", label=f"converged ({ok.sum()} runs)")
    ax.scatter(cl.measured_error_mm[~ok], cl.error_mm[~ok], s=40, color=TEXT, marker="x",
               label=f"did not converge ({(~ok).sum()} runs)")
    lim = max(cl.measured_error_mm.max(), cl.error_mm.max()) * 1.05
    ax.plot([0, lim], [0, lim], color=TEXT_2, lw=1, ls="--")
    ax.annotate("measured = true", (lim * 0.72, lim * 0.72), xytext=(-10, 8),
                textcoords="offset points", fontsize=8, color=TEXT_2, rotation=45)
    tol = 1000 * P.cl_tolerance
    ax.axvline(tol, color=TEXT_2, lw=1, ls=":")
    ax.annotate("stopping tolerance", (tol, lim * 0.97), xytext=(4, 0), textcoords="offset points",
                fontsize=8, color=TEXT_2, va="top")
    ax.set_xlim(0, lim)
    ax.set_ylim(0, lim)
    ax.set_aspect("equal")
    ax.set_xlabel("final error measured by camera [mm]")
    ax.set_ylabel("true final error [mm]")
    ax.set_title(f"Closed loop: measured vs true error (k = {K_MAIN:g} N·m/rad, all runs)", loc="left")
    ax.legend(loc="upper left", fontsize=8)
    #ax.text(0, -0.16, "Runs that ran out of lock budget get one final measurement, which can land\n"
           # "below tolerance by chance (camera noise).", transform=ax.transAxes, fontsize=8, color=TEXT_2)
    save(fig, "fig6_measured_vs_true_error.png")


# ------------------------------------------------------------------ figure 7
def fig7(target="D", payload=0.25, exaggeration=10):
    """Concept figure: how lock flex bends the arm away from the planned pose.
    Flex only (no locking noise), rigid open loop. Not from the CSV: one small simulation."""
    from controllers import OpenLoopController
    from model import Model
    from planner import Planner

    LINK, ACTIVE, LOCKED, PAYLOAD = "#22314a", "#3d7a72", "#e8352a", "#b5763f"
    k = K_MAIN
    target_xy = np.array(P.targets[target])
    q_plan = Planner().ik(target_xy)                          # pose the planner intends
    robot = Model(payload=payload, lock_stiffness=k)          # flex, no noise
    OpenLoopController().run(target_xy, robot)
    q_real = robot.state.q.copy()                             # pose after sagging
    sag_deg = np.rad2deg(q_real - q_plan)
    q_exag = q_plan + exaggeration * (q_real - q_plan)        # magnify the angle deviation

    model = Model()
    planned = 1000 * model.joint_positions(q_plan)
    real = 1000 * model.joint_positions(q_real)
    exag = 1000 * model.joint_positions(q_exag)
    miss_mm = np.linalg.norm(real[-1] - planned[-1])

    fig, axes = plt.subplots(1, 2, figsize=(12, 4.8), sharex=True, sharey=True)
    panels = [(axes[0], real, "(a) True scale"),
              (axes[1], exag, f"(b) Angle deviation exaggerated x{exaggeration}")]
    for ax, pts, title in panels:
        ax.axhline(0, color="#888888", lw=4, zorder=1)                          # ceiling
        ax.plot(planned[:, 0], planned[:, 1], "--", color=TEXT_2, lw=2, zorder=2,
                label="planned pose (rigid-lock assumption)")
        ax.plot(pts[:, 0], pts[:, 1], "-", color=LINK, lw=4, solid_capstyle="round", zorder=3,
                label="actual pose after locks sag")
        ax.scatter(*pts[0], s=150, color=ACTIVE, zorder=5)
        ax.scatter(pts[1:3, 0], pts[1:3, 1], s=120, color=LOCKED, zorder=5)
        ax.scatter(*pts[-1], s=120, color=PAYLOAD, zorder=5)
        ax.plot(*(1000 * target_xy), marker="D", ms=8, color=ACTIVE, zorder=4)
        ax.set_title(title, loc="left")
        ax.set_aspect("equal")
        ax.set_xlabel("x [mm]")
        ax.grid(alpha=0.5)

    # annotate the joint sags and the ee miss on the exaggerated panel
    ax = axes[1]
    for j, (name, offset) in enumerate([("joint 1", (-70, -28)), ("joint 2", (-80, -26))], start=1):
        ax.annotate(f"{name}: {sag_deg[j]:+.1f}° from plan", exag[j], xytext=offset,
                    textcoords="offset points", fontsize=9, color=TEXT,
                    arrowprops=dict(arrowstyle="-", color=TEXT_2, lw=0.8))
    ax.annotate(f"target\n(ee misses by {miss_mm:.1f} mm\nat true scale)", 1000 * target_xy,
                xytext=(12, 18), textcoords="offset points", fontsize=9, color=TEXT)
    axes[0].set_ylabel("y [mm]")
    axes[0].legend(loc="lower left", fontsize=9)
    fig.suptitle(f"Lock flex: target {target}, payload {1000 * payload:.0f} g, "
                 f"lock stiffness {k:g} N·m/rad (no locking noise)",
                 x=0.01, ha="left", fontsize=12, color=TEXT)
    fig.tight_layout()
    save(fig, "fig7_flex_illustration.png")


# ------------------------------------------------------------------ figure 8
def fig8(path="results/error_sources.csv"):
    """Error-source breakdown: flex only vs locking noise only vs both (k = K_MAIN)."""
    all_df = pd.read_csv(path)
    df = all_df[all_df.payload_g == PAYLOAD_MAX]
    conditions = ["flex only", "noise only", "both"]
    labels = {"flex only": "flex only\n(no locking noise)",
              "noise only": "locking noise only\n(rigid locks)",
              "both": "flex + locking noise\n(main experiment)"}

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.5, 4.3), gridspec_kw={"width_ratios": [1.6, 1]})

    # (a) mean error at the heaviest payload, one group per condition
    means = df.groupby(["condition", "controller"]).error_mm.mean().unstack()
    width = 0.2
    x = np.arange(len(conditions))
    for i, c in enumerate(CONTROLLERS):
        xs = x + (i - 1.5) * width
        ax1.bar(xs, means.loc[conditions, c], width=width - 0.03, color=COLOR[c], label=c)
        if c == "oracle":                                      # a zero-height bar is invisible: label it
            for xi, cond in zip(xs, conditions):
                if means.loc[cond, c] < 0.05:
                    ax1.annotate(f"{means.loc[cond, c]:.2f}", (xi, 0), xytext=(0, 3),
                                 textcoords="offset points", ha="center", fontsize=8, color=TEXT)
    ax1.set_xticks(x, [labels[c] for c in conditions])
    ax1.set_ylabel("mean final ee error [mm]")
    ax1.set_title(f"(a) Error by source  (payload {PAYLOAD_MAX:.0f} g, k = {K_MAIN:g} N·m/rad)",
                  loc="left")
    ax1.grid(axis="x", visible=False)
    ax1.legend(loc="upper center", fontsize=9)

    # (b) closed loop: extra lock cycles vs payload, per condition
    #     conditions are drawn in one ink with different line styles (colors stay reserved for controllers)
    cl = all_df[all_df.controller == "closed loop"]
    styles = {"flex only": "--", "noise only": ":", "both": "-"}
    for cond in conditions:
        g = cl[cl.condition == cond].groupby("payload_g").extra_locks.mean()
        ax2.plot(g.index, g.values, styles[cond], color=TEXT, marker="o", markersize=5, label=cond)
        ax2.annotate(cond, (g.index[-1], g.values[-1]), xytext=(8, 0), textcoords="offset points",
                     va="center", fontsize=9, color=TEXT)
    ax2.set_xticks(sorted(cl.payload_g.unique()))
    ax2.set_xlim(-15, PAYLOAD_MAX * 1.4)
    ax2.set_ylim(bottom=0)
    ax2.set_xlabel("true payload [g]")
    ax2.set_ylabel("closed-loop extra lock cycles (mean)")
    ax2.set_title("(b) Lock-cycle cost of correcting each source", loc="left")
    ax2.legend(loc="upper left", fontsize=9)

    fig.text(0.01, -0.03, 
             "Mean over 5 targets x 20 runs.", fontsize=8, color=TEXT_2)
    fig.tight_layout()
    save(fig, "fig8_error_sources.png")

if __name__ == "__main__":
    df = pd.read_csv(RESULTS)
    fig1(df)
    fig1_slide(df)
    fig2(df)
    fig3(df)
    fig4(df)
    fig5(df)
    fig6(df)
    fig7()
    if os.path.exists("results/error_sources.csv"):
        fig8()