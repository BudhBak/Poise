"""SymbioGrip benchmark figures, drawn only from evaluator.py outputs (no metric is recomputed here).

Figures (PNG + PDF) written to telemetry/results/figures/:
  fig1_paired_<dataset>   six paired panels (one thin line per seed across A/B/C, median marker);
                          the panel subtitle prints the Holm-corrected C-B p-value from evaluation.json
  fig2_controls           forest plot of the paired C-B median difference (95% bootstrap CI) for movement
                          time and lateral error SD across every dataset, incl. the null-grip and the
                          dose-matched controls
  fig3_timeseries         one seed: true grip force and applied damping over time, modes B and C
With --planar (after evaluate_planar.py and verify_planar.py; every figure carries the SIL tag):
  fig_planar1_trajectories   corridor lap (A vs F) and lateral error along the lap for A, I, F, T
  fig_planar2_tremor         median displacement PSD (A, I, F, T) and per-operator tremor-band change vs A
  fig_planar3_saturation     force direction error, force scale and motor currents vs heading at B = 36
  fig_planar4_dose_matched   F vs isotropic damping at F's mean dose, paired by operator
  fig_planar5_stress         tremor sweep 5-25 Hz, corner overshoot, wall press / slam penetration

Usage:  python plot_benchmarks.py [--results telemetry/results] [--data telemetry/data_sil] [--planar]
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

REPO = Path(__file__).resolve().parents[2]

# Reference categorical palette, slots 1-3 (validated all-pairs, light mode); text stays in ink tokens.
MODE_COLOR = {"A": "#2a78d6", "B": "#eb6834", "C": "#1baf7a"}
MODE_LABEL = {"A": "A  no assistance", "B": "B  fixed damping", "C": "C  adaptive damping"}
INK, INK2, GRID, SURFACE = "#0b0b0b", "#52514e", "#e4e3df", "#fcfcfb"

PANELS = [
    ("mt_s", "Movement time", "s"),
    ("sd_lat_mm", "Lateral error SD", "mm"),
    ("contacts", "Wall contacts", "count"),
    ("jerk_long_rms", "Longitudinal RMS jerk", "m/s³"),
    ("jerk_trans_rms", "Transverse RMS jerk", "m/s³"),
    ("mean_damping", "Mean applied damping", "N·s/m"),
]

DATASET_LABEL = {
    "causal": "Causal grip (primary)",
    "null_grip": "Null grip (control)",
    "sensitivity_causal_dose_matched_B8.22": "Dose-matched B = 8.22",
    "sensitivity_causal_k0": "Schmidt k = 0",
    "sensitivity_causal_k0.08": "Schmidt k = 0.08",
}


def style():
    plt.rcParams.update({
        "figure.facecolor": SURFACE, "axes.facecolor": SURFACE, "savefig.facecolor": SURFACE,
        "axes.edgecolor": GRID, "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2,
        "text.color": INK, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6,
        "axes.spines.top": False, "axes.spines.right": False, "font.size": 9,
        "axes.titlesize": 10, "axes.titleweight": "bold", "axes.titlelocation": "left",
    })


def save(fig, out: Path, stem: str):
    out.mkdir(parents=True, exist_ok=True)
    for ext in ("png", "pdf"):
        # No CreationDate in the PDF: re-running the pipeline must reproduce the committed bytes.
        meta = {"CreationDate": None} if ext == "pdf" else None
        fig.savefig(out / f"{stem}.{ext}", dpi=200, bbox_inches="tight", metadata=meta)
    plt.close(fig)
    print(f"[plot] {out / stem}.png / .pdf")


def pair_stat(ev: dict, metric: str, pair: str) -> dict | None:
    for p in ev["metrics"].get(metric, {}).get("pairs", []):
        if p["pair"] == pair:
            return p
    return None


def fmt_p(p: float) -> str:
    return f"{p:.2g}" if p >= 0.001 else f"{p:.1e}"


def fig1(results: Path, name: str, out: Path):
    df = pd.read_csv(results / name / "per_trial_metrics.csv")
    ev = json.loads((results / name / "evaluation.json").read_text())
    modes = [m for m in "ABC" if m in set(df["mode"])]
    fig, axes = plt.subplots(2, 3, figsize=(10.5, 6.2), constrained_layout=True)
    rng = np.random.default_rng(0)
    for ax, (col, title, unit) in zip(axes.flat, PANELS):
        wide = df.pivot(index="run", columns="mode", values=col)[modes]
        x = np.arange(len(modes))
        jitter = rng.uniform(-0.06, 0.06, size=len(wide)) if col == "contacts" else np.zeros(len(wide))
        for j, (_, row) in enumerate(wide.iterrows()):
            ax.plot(x + jitter[j], row.values, color=INK2, alpha=0.25, lw=0.8, zorder=1)
        for i, m in enumerate(modes):
            ax.scatter(np.full(len(wide), i) + jitter, wide[m], s=22, color=MODE_COLOR[m],
                       edgecolor=SURFACE, linewidth=1.0, zorder=3)
            med = float(np.median(wide[m]))
            ax.plot([i - 0.22, i + 0.22], [med, med], color=INK, lw=2, zorder=4, solid_capstyle="round")
        ax.set_xticks(x, modes)
        ax.set_xlim(-0.5, len(modes) - 0.5)
        ax.set_ylabel(unit)
        ax.set_title(title, pad=16)
        if col == "contacts":
            ax.yaxis.get_major_locator().set_params(integer=True)
        cb = pair_stat(ev, col, "C-B")
        if cb is not None:
            ax.text(0.0, 1.01, f"C−B median {cb['median_diff']:+.3g}, Holm p = {fmt_p(cb['p_holm'])}",
                    transform=ax.transAxes, va="bottom", ha="left", fontsize=7.5, color=INK2,
                    bbox=dict(fc=SURFACE, ec="none", pad=0.5))
    handles = [plt.Line2D([], [], marker="o", ls="", color=MODE_COLOR[m], label=MODE_LABEL[m]) for m in modes]
    handles.append(plt.Line2D([], [], color=INK, lw=2, label="median"))
    fig.legend(handles=handles, loc="lower center", ncol=4, frameon=False, bbox_to_anchor=(0.5, -0.06))
    man = ev["info"]["manifest"]
    fig.suptitle(f"{DATASET_LABEL.get(name, name)}: SIL, {man['runs']} seeds, paired by seed "
                 f"(lines join the same seed across modes)", x=0.01, ha="left", fontsize=11, fontweight="bold")
    save(fig, out, f"fig1_paired_{name}")


def fig2(results: Path, out: Path):
    names = [n for n in DATASET_LABEL if (results / n / "evaluation.json").exists()]
    metrics = [("mt_s", "Movement time, C − B [s]"), ("sd_lat_mm", "Lateral error SD, C − B [mm]")]
    fig, axes = plt.subplots(1, 2, figsize=(10, 0.55 * len(names) + 1.4), constrained_layout=True, sharey=True)
    y = np.arange(len(names))[::-1]
    for ax, (col, title) in zip(axes, metrics):
        for yi, n in zip(y, names):
            ev = json.loads((results / n / "evaluation.json").read_text())
            p = pair_stat(ev, col, "C-B")
            lo, hi = p["ci95"]
            sig = p["p_holm"] < 0.05
            ax.plot([lo, hi], [yi, yi], color=MODE_COLOR["C"], lw=2, solid_capstyle="round")
            ax.scatter([p["median_diff"]], [yi], s=40, zorder=3, color=MODE_COLOR["C"] if sig else SURFACE,
                       edgecolor=MODE_COLOR["C"], linewidth=1.6)
            ax.text(1.0, yi, f"  p={fmt_p(p['p_holm'])}", transform=ax.get_yaxis_transform(), va="center",
                    fontsize=7.5, color=INK2)
        ax.axvline(0, color=INK2, lw=0.8)
        ax.set_title(title)
        ax.grid(axis="y", visible=False)
    axes[0].set_yticks(y, [DATASET_LABEL[n] for n in names])
    fig.suptitle("Adaptive (C) minus fixed (B): paired median difference, 95% bootstrap CI "
                 "(filled = Holm p < 0.05; negative = C lower)", x=0.01, ha="left", fontsize=10.5,
                 fontweight="bold")
    save(fig, out, "fig2_controls")


def fig3(data: Path, out: Path, run: int = 1):
    fig, axes = plt.subplots(2, 1, figsize=(9, 5), sharex=True, constrained_layout=True)
    for m in "BC":
        f = data / "causal" / f"trial_mode_{m}_run_{run}_sil.csv"
        if not f.exists():
            continue
        d = pd.read_csv(f)
        t = d["t_ms"] / 1000.0
        axes[0].plot(t, d["grip_true_N"], color=MODE_COLOR[m], lw=1.6, label=MODE_LABEL[m])
        axes[1].plot(t, d["damping_Nspm"], color=MODE_COLOR[m], lw=2, label=MODE_LABEL[m])
        axes[1].annotate(f"{m}", (t.iloc[-1], d["damping_Nspm"].iloc[-1]), xytext=(4, 0),
                         textcoords="offset points", va="center", color=INK, fontsize=9)
    axes[0].set_ylabel("simulated grip [N]")
    axes[0].set_title("Simulated operator grip force (causal model: rises with path demand)")
    axes[1].set_ylabel("damping [N·s/m]")
    axes[1].set_xlabel("time [s]")
    axes[1].set_title("Damping applied by the firmware engine (C adapts; B is constant)")
    axes[0].legend(frameon=False, loc="upper right")
    fig.suptitle(f"Seed {run}, causal grip model", x=0.01, ha="left", fontsize=11, fontweight="bold")
    save(fig, out, "fig3_timeseries")


# =========================================================================================================
# Planar (2-D CoreXY) figures: python plot_benchmarks.py --planar
# Per-trial metrics come from evaluate_planar.py (same code as the pre-registered analysis), the frontier
# from telemetry/results/planar/summary.json, the stress panels from telemetry/results/planar/stress.json.
# =========================================================================================================
PLANAR_COLOR = {"A": "#2a78d6", "I": "#eb6834", "C": "#1baf7a", "F": "#7b4fd0", "T": "#d1407f", "V": "#8c7a1e",
                "X": "#52514e"}
PLANAR_LABEL = {"A": "A  coast", "I": "I  isotropic 13", "C": "C  isotropic adaptive", "F": "F  tangent 24",
                "T": "T  tangent adaptive", "V": "V  speed-scheduled iso", "X": "X  world-axis aniso"}
SIL_TAG = "SIL simulation (modelled plant and operator). Not hardware data; not yet run on an UNO R4"


def _planar_suptitle(fig, text: str):
    fig.suptitle(f"{text}\n{SIL_TAG}", x=0.01, ha="left", fontsize=10.5, fontweight="bold")


def planar_fig_trajectories(data: Path, out: Path, run: int = 1):
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    fig = plt.figure(figsize=(11, 5.2), constrained_layout=True)
    gs = fig.add_gridspec(4, 2, width_ratios=[1.0, 1.35])
    ax0 = fig.add_subplot(gs[:, 0])
    th = np.linspace(0, 2 * np.pi, 1200)
    r = 0.040 + 0.0023 * np.sin(4 * th)
    for off in (-0.00135, 0.00135):
        # walls: offset along the curve normal (exact for the plot scale)
        dr = 0.0023 * 4 * np.cos(4 * th)
        nx, ny = r * np.cos(th) + dr * np.sin(th), r * np.sin(th) - dr * np.cos(th)
        n = np.hypot(nx, ny)
        ax0.plot(1000 * (r * np.cos(th) + off * nx / n), 1000 * (r * np.sin(th) + off * ny / n), color=INK2, lw=0.8)
    for m in ("A", "F"):
        df = pd.read_csv(data / "flower" / "main" / f"trial_mode_{m}_run_{run}_sil2d.csv")
        ax0.plot(1000 * df.x_m, 1000 * df.y_m, color=PLANAR_COLOR[m], lw=0.9, label=PLANAR_LABEL[m])
    ax0.set_aspect("equal")
    ax0.set_xlabel("x, mm")
    ax0.set_ylabel("y, mm")
    ax0.set_title(f"Flower corridor (2.70 mm slot), operator {run}")
    ax0.legend(loc="center", frameon=False, fontsize=8)
    axes = [fig.add_subplot(gs[i, 1]) for i in range(4)]
    for ax, m in zip(axes, ("A", "I", "F", "T")):
        df = pd.read_csv(data / "flower" / "main" / f"trial_mode_{m}_run_{run}_sil2d.csv")
        ax.axhspan(1.35, 2.2, color=GRID, lw=0)
        ax.axhspan(-2.2, -1.35, color=GRID, lw=0)
        ax.plot(np.degrees(df.theta_rad), 1000 * df.lat_err_m, color=PLANAR_COLOR[m], lw=0.8)
        ax.set_ylim(-2.2, 2.2)
        ax.set_xlim(0, 360)
        ax.set_ylabel("mm", labelpad=2)
        ax.text(0.005, 0.93, f"{PLANAR_LABEL[m]}   MT {df.t_ms.iloc[-1] / 1000:.2f} s, SD {1000 * df.lat_err_m.std():.2f} mm",
                transform=ax.transAxes, va="top", fontsize=8, color=INK)
        if m != "T":
            ax.tick_params(labelbottom=False)
    axes[0].set_title("Lateral error along the lap (grey = beyond the wall)")
    axes[-1].set_xlabel("progress around the corridor, deg")
    _planar_suptitle(fig, "Planar trajectories")
    save(fig, out, "fig_planar1_trajectories")


def planar_fig_tremor(data: Path, results: Path, out: Path):
    from scipy.signal import welch
    import evaluate_planar as ep
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 4.3), constrained_layout=True, gridspec_kw={"width_ratios": [1.2, 1]})
    a1.axvspan(4, 20, color=GRID, lw=0, label="tremor band 4-20 Hz")
    for m in ("A", "I", "F", "T"):
        psds = []
        for f in sorted((data / "flower" / "main").glob(f"trial_mode_{m}_run_*_sil2d.csv")):
            df = pd.read_csv(f)
            fs = 1000.0 / float(np.median(np.diff(df.t_ms)))
            fr, px = welch(df.x_m.to_numpy() - df.x_m.mean(), fs=fs, nperseg=256)
            _, py = welch(df.y_m.to_numpy() - df.y_m.mean(), fs=fs, nperseg=256)
            psds.append(px + py)
        a1.semilogy(fr, np.median(psds, axis=0) * 1e12, color=PLANAR_COLOR[m], lw=1.2, label=PLANAR_LABEL[m])
    a1.set_xlim(1, 30)
    a1.set_xlabel("frequency, Hz")
    a1.set_ylabel("displacement PSD, µm²/Hz (median over operators)")
    a1.set_title("Displacement spectrum, flower corridor")
    a1.legend(frameon=False, fontsize=8)
    main = ep.load(data / "flower" / "main", "flower")
    a = main[main["mode"] == "A"].set_index("run")["trem_um"]
    order = ["I", "C", "V", "X", "F", "T"]
    for i, m in enumerate(order):
        c = main[main["mode"] == m].set_index("run")["trem_um"]
        red = 100 * (c - a) / a
        jit = (np.arange(len(red)) % 5 - 2) * 0.05
        a2.scatter(i + jit, red.values, s=10, color=PLANAR_COLOR[m], alpha=0.6, lw=0)
        a2.plot([i - 0.28, i + 0.28], [red.median()] * 2, color=INK, lw=1.6)
        a2.text(i, red.min() - 2.5, f"{red.median():+.0f} %", ha="center", va="top", fontsize=8)
    a2.axhline(0, color=INK2, lw=0.8)
    a2.set_ylim(-46, 3)
    a2.set_xticks(range(len(order)), order)
    a2.set_ylabel("tremor-band displacement vs. Mode A, %")
    a2.set_title("Per-operator change vs. coasting (bar = median)")
    s = json.loads((results / "planar" / "summary.json").read_text(encoding="utf-8"))
    mt = {m: s["flower_modes"][m]["mt_s"] for m in order}
    a2.set_xticklabels([f"{m}\n{mt[m]:.1f} s" for m in order])
    a2.set_xlabel("mode / median movement time (label under each column = median change)")
    _planar_suptitle(fig, "Planar tremor: spectrum and reduction (20 operators, seed 2026)")
    save(fig, out, "fig_planar2_tremor")


def planar_fig_saturation(results: Path, out: Path):
    st = json.loads((results / "planar" / "stress.json").read_text(encoding="utf-8"))["saturation"]
    c = np.array(st["curve"])  # ang, speed, cmd_dir, real_dir, scale, ia, ib
    fig, axes = plt.subplots(1, 3, figsize=(11.5, 3.9), constrained_layout=True)
    speeds = sorted(set(c[:, 1]))
    shades = ["#9ec3ee", "#4f8fdc", "#1c4f94"]
    for v, col in zip(speeds, shades):
        k = c[:, 1] == v
        err = np.abs(np.angle(np.exp(1j * (c[k, 3] - c[k, 2]))))
        axes[0].semilogy(c[k, 0], np.maximum(err, 1e-10), "o", ms=2.5, color=col, label=f"{v:.2f} m/s")
        axes[1].plot(c[k, 0], c[k, 4], "-", color=col, lw=1.2, label=f"{v:.2f} m/s")
    axes[0].axhline(1e-4, color="#c0392b", lw=1, ls="--")
    axes[0].text(2, 1.4e-4, "check limit 1e-4 rad", color="#c0392b", fontsize=8)
    axes[0].set_ylim(1e-10, 1e-2)
    axes[0].set_title("Realised vs. commanded force direction")
    axes[0].set_ylabel("direction error, rad (floor 1e-10)")
    axes[1].set_title("Force scale after the current limit")
    axes[1].set_ylabel("|F realised| / |F commanded|")
    k = c[:, 1] == speeds[-1]
    axes[2].plot(c[k, 0], c[k, 5], color=PLANAR_COLOR["F"], lw=1.3, label="motor A current")
    axes[2].plot(c[k, 0], c[k, 6], color=PLANAR_COLOR["I"], lw=1.3, label="motor B current")
    for lim in (st["i_max"], -st["i_max"]):
        axes[2].axhline(lim, color=INK2, lw=0.8, ls=":")
    axes[2].set_title(f"Currents at {speeds[-1]:.2f} m/s (diagonals load one motor)")
    axes[2].set_ylabel("A")
    for ax in axes:
        ax.set_xlabel("motion heading, deg")
        ax.set_xticks(range(0, 361, 90))
    axes[0].legend(frameon=False, fontsize=8, loc="upper right")
    axes[2].set_ylim(-1.75, 1.6)
    axes[2].legend(frameon=False, fontsize=8, loc="lower center", ncol=2)
    _planar_suptitle(fig, "Planar force saturation, B = 36 N*s/m (direction-preserving current limit)")
    save(fig, out, "fig_planar3_saturation")


def planar_fig_dose_matched(data: Path, out: Path):
    import evaluate_planar as ep
    f = ep.load(data / "flower" / "main", "flower")
    f = f[f["mode"] == "F"].set_index("run")
    d = ep.load(data / "flower" / "dose_matched_F", "flower").set_index("run")
    panels = [("mt_s", "Movement time", "s"), ("trem_um", "Tremor-band displacement", "µm"),
              ("lat_sd_mm", "Lateral error SD", "mm"), ("contacts", "Wall contacts", "count")]
    fig, axes = plt.subplots(1, 4, figsize=(11.5, 3.6), constrained_layout=True)
    for ax, (k, title, unit) in zip(axes, panels):
        for run in f.index:
            ax.plot([0, 1], [d.loc[run, k], f.loc[run, k]], color=GRID, lw=0.9)
        ax.scatter(np.zeros(len(d)), d[k], s=12, color=PLANAR_COLOR["I"], zorder=3)
        ax.scatter(np.ones(len(f)), f[k], s=12, color=PLANAR_COLOR["F"], zorder=3)
        ax.plot([0, 1], [d[k].median(), f[k].median()], color=INK, lw=1.8, marker="D", ms=5, zorder=4)
        ax.set_xticks([0, 1], [f"I at {d['dose'].mean():.2f}", "F tangent"])
        ax.set_xlim(-0.35, 1.35)
        ax.set_title(title)
        ax.set_ylabel(unit)
    _planar_suptitle(fig, "Dose-matched comparison: tangent F vs. isotropic damping at F's mean dose (paired by operator)")
    save(fig, out, "fig_planar4_dose_matched")


def planar_fig_stress(results: Path, out: Path):
    st = json.loads((results / "planar" / "stress.json").read_text(encoding="utf-8"))
    fig, axes = plt.subplots(1, 3, figsize=(11.5, 3.9), constrained_layout=True)
    for m, ls in (("F", "-"), ("I", "--")):
        rows = [t for t in st["tremor_sweep"] if t["mode"] == m]
        fr = [t["freq_hz"] for t in rows]
        axes[0].plot(fr, [t["b_across"] for t in rows], ls, marker="o", ms=3, color=PLANAR_COLOR[m], label=f"{m} across path")
        axes[0].plot(fr, [t["b_along"] for t in rows], ls, marker="s", ms=3, color=PLANAR_COLOR[m], alpha=0.55,
                     label=f"{m} along path")
    axes[0].axhspan(24 * 0.85, 24 * 1.15, color=GRID, lw=0, label="F design +-15 %")
    axes[0].set_xlabel("cross-path oscillation frequency, Hz")
    axes[0].set_ylabel("measured damping, N*s/m")
    axes[0].set_title("Tremor sweep 5-25 Hz (glide 0.05 m/s)")
    axes[0].set_ylim(0, 30)
    axes[0].legend(frameon=False, fontsize=7, loc="lower right", ncol=2, bbox_to_anchor=(1.0, 0.14))
    modes = [r["mode"] for r in st["corners"]]
    for i, r in enumerate(st["corners"]):
        o = 1000 * np.array(r["overshoot_m"])
        axes[1].bar(i, o.max(), color=PLANAR_COLOR[r["mode"]], alpha=0.85, width=0.6)
        axes[1].scatter([i] * 4, o, s=10, color=INK, zorder=3)
    axes[1].set_xticks(range(len(modes)), modes)
    axes[1].set_ylabel("overshoot past the corner, mm")
    axes[1].set_title("Corner overshoot, 30 mm square at 0.1 m/s")
    axes[1].text(0.02, 0.97, "bar = worst corner, dots = 4 corners\nstiff, lightly damped hand (stress case)",
                 transform=axes[1].transAxes, va="top", fontsize=7.5, color=INK2)
    axes[1].set_ylim(0, 13)
    w = st["walls"]
    wm = [x["mode"] for x in w if x["scenario"] == "press"]
    xs = np.arange(len(wm))
    for j, (sc, hatch) in enumerate((("press", ""), ("slam", "//"))):
        vals = [1000 * x["max_penetration_m"] for x in w if x["scenario"] == sc]
        axes[2].bar(xs + (j - 0.5) * 0.38, vals, width=0.36, color=[PLANAR_COLOR[m] for m in wm], hatch=hatch,
                    edgecolor=SURFACE, label=sc)
    axes[2].set_xticks(xs, wm)
    axes[2].set_ylabel("max wall penetration, mm")
    axes[2].set_title("Wall press / slam (walls active)")
    axes[2].legend(frameon=False, fontsize=8, loc="upper left")
    axes[2].set_ylim(0, 2.0)
    _planar_suptitle(fig, "Planar stress tests (verify_planar.py P15-P16)")
    save(fig, out, "fig_planar5_stress")


def planar_figures(results: Path, out: Path):
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    data = REPO / "telemetry" / "data_sil2d"
    planar_fig_trajectories(data, out)
    planar_fig_tremor(data, results, out)
    planar_fig_saturation(results, out)
    planar_fig_dose_matched(data, out)
    planar_fig_stress(results, out)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--results", type=Path, default=REPO / "telemetry" / "results")
    ap.add_argument("--data", type=Path, default=REPO / "telemetry" / "data_sil")
    ap.add_argument("--planar", action="store_true", help="draw only the planar (2-D) figures")
    args = ap.parse_args(argv)
    style()
    out = args.results / "figures"
    if args.planar:
        planar_figures(args.results, out)
        return 0
    for name in ("causal", "null_grip", "sensitivity_causal_dose_matched_B8.22"):
        if (args.results / name / "per_trial_metrics.csv").exists():
            fig1(args.results, name, out)
    fig2(args.results, out)
    fig3(args.data, out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
