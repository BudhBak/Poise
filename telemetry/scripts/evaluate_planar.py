"""Statistics for the planar (2-D CoreXY) SIL datasets written by firmware/sim/planar_bench.

The analysis plan is pre-registered in docs/Planar2D.md section 6; this file is hashed with it.

Every comparison is made against the ISOTROPIC SPEED-ACCURACY FRONTIER, not against one fixed damper:
for each operator seed r the isotropic sweep (Mode A = B 0, Mode I at ISO_LEVELS) gives points
(movement time, metric). A candidate trial's FRONTIER RESIDUAL is

    100 * (metric - frontier_r(MT)) / frontier_r(MT)        [%]

where frontier_r is the piecewise-linear interpolation through that seed's isotropic points sorted by MT
(np.interp; MTs outside the sweep are clamped and counted as "extrapolated"). A negative residual means the
candidate is more accurate than ANY isotropic damper that moves at the same speed would be, so slowing the
hand down cannot explain it. A dose-matched isotropic control (Mode I at the candidate's mean damping) is
reported as well.

Usage:
    python evaluate_planar.py --data telemetry/data_sil2d --out telemetry/results/planar
    python evaluate_planar.py --data telemetry/data_sil2d --print-dose F     (pipeline helper)
"""
from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.signal import butter, savgol_filter, sosfiltfilt
from scipy.stats import wilcoxon

REPO = Path(__file__).resolve().parents[2]
ISO_LEVELS = ["1", "2", "3", "4.5", "6", "8", "10", "13", "16", "20", "28", "36"]
TREM_BAND_HZ = (4.0, 20.0)
LAT_HP_HZ = 2.0
HOLD_SETTLE_S = 0.3
ALPHA = 0.05
FNAME = re.compile(r"trial_mode_(\w)_run_(\d+)_sil2d\.csv$")


# ------------------------------------------------------------------------------------------ metrics
def _band_rms_um(x: np.ndarray, y: np.ndarray, fs: float) -> float:
    if len(x) < 40:
        return float("nan")
    sos = butter(2, TREM_BAND_HZ, btype="band", fs=fs, output="sos")
    return float(np.sqrt(np.mean(sosfiltfilt(sos, x) ** 2 + sosfiltfilt(sos, y) ** 2)) * 1e6)


def flower_metrics(df: pd.DataFrame) -> dict:
    t = df.t_ms.to_numpy() / 1000.0
    dt = float(np.median(np.diff(t)))
    fs = 1.0 / dt
    x, y = df.x_m.to_numpy(), df.y_m.to_numpy()
    win = max(7, int(round(0.11 / dt)) | 1)
    jx = savgol_filter(x, win, 4, deriv=3, delta=dt)
    jy = savgol_filter(y, win, 4, deriv=3, delta=dt)
    e = win // 2
    lat = df.lat_err_m.to_numpy() * 1000.0
    sos_hp = butter(2, LAT_HP_HZ, btype="high", fs=fs, output="sos")
    return {
        "mt_s": float(t[-1]),
        "lat_sd_mm": float(lat.std()),
        "trem_um": _band_rms_um(x, y, fs),
        "lat_hf_mm": float(np.std(sosfiltfilt(sos_hp, lat))),
        "jerk_mps3": float(np.sqrt(np.mean((jx ** 2 + jy ** 2)[e:-e]))),
        "contacts": int(df.contacts.iloc[-1]),
        "dose": float(df.dose_Nspm.mean()),
        "b_along": float(df.b_along.mean()),
        "b_across": float(df.b_across.mean()),
        "pc_beta_ticks": int((df.pc_beta > 0).sum()),
    }


def reach_metrics(df: pd.DataFrame, meta: dict) -> dict:
    t = df.t_ms.to_numpy() / 1000.0
    fs = 1.0 / float(np.median(np.diff(t)))
    entry = meta["entry_ms"] / 1000.0
    d = np.hypot(df.x_m - meta["target_x"], df.y_m - meta["target_y"]).to_numpy() * 1000.0
    hold = t >= entry + HOLD_SETTLE_S
    h = t >= entry
    return {
        "mt_s": float(entry),
        "hold_rms_mm": float(np.sqrt(np.mean(d[hold] ** 2))),
        "hold_max_mm": float(d[hold].max()),
        "hold_trem_um": _band_rms_um(df.x_m.to_numpy()[h], df.y_m.to_numpy()[h], fs),
        "dose": float(df.dose_Nspm.mean()),
        "heading_rad": meta["heading_rad"],
    }


def read_trial(path: Path, task: str) -> dict:
    meta = {}
    with open(path, encoding="utf-8") as fh:
        for line in fh:
            if line.startswith("# reach"):
                meta = {k: float(v) for k, v in (kv.split("=") for kv in line.split()[2:])}
    df = pd.read_csv(path, comment="#")
    if task == "reach":
        if meta.get("entry_ms", -1) < 0:
            raise SystemExit(f"{path}: the stylus never reached the target")
        return reach_metrics(df, meta)
    return flower_metrics(df)


def load(d: Path, task: str) -> pd.DataFrame:
    rows = []
    for f in sorted(d.glob("trial_mode_*_sil2d.csv")):
        m = FNAME.search(f.name)
        r = read_trial(f, task)
        r.update(mode=m[1], run=int(m[2]))
        rows.append(r)
    if not rows:
        raise SystemExit(f"no planar trials in {d}")
    man = json.loads((d / "manifest.json").read_text(encoding="utf-8"))
    if man.get("data_kind") != "sil_planar":
        raise SystemExit(f"{d}: manifest data_kind {man.get('data_kind')!r} is not sil_planar")
    if man.get("task", "flower") != task:
        raise SystemExit(f"{d}: manifest task {man.get('task')!r} != {task!r}")
    return pd.DataFrame(rows)


# ------------------------------------------------------------------------------------------ frontier
class Frontier:
    def __init__(self, main: pd.DataFrame, sweep: dict[str, pd.DataFrame]):
        self.levels = {0.0: main[main["mode"] == "A"].set_index("run")}
        for b, df in sweep.items():
            self.levels[float(b)] = df[df["mode"] == "I"].set_index("run")

    def residuals(self, cand: pd.DataFrame, metric: str) -> tuple[pd.Series, int]:
        out, extrap = {}, 0
        for run, row in cand.set_index("run").iterrows():
            pts = sorted((lv.loc[run, "mt_s"], lv.loc[run, metric]) for lv in self.levels.values())
            xs, ys = np.array(pts).T
            if not xs[0] <= row["mt_s"] <= xs[-1]:
                extrap += 1
            ref = float(np.interp(row["mt_s"], xs, ys))
            out[run] = 100.0 * (row[metric] - ref) / ref
        return pd.Series(out).sort_index(), extrap

    def medians(self, metric: str) -> list[tuple[float, float, float]]:
        return [(b, float(lv["mt_s"].median()), float(lv[metric].median())) for b, lv in sorted(self.levels.items())]


def holm(pvals: dict[str, float]) -> dict[str, float]:
    order = sorted(pvals, key=pvals.get)
    m, adj, running = len(order), {}, 0.0
    for i, k in enumerate(order):
        running = max(running, min(1.0, (m - i) * pvals[k]))
        adj[k] = running
    return adj


def one_sided(x: pd.Series, alternative: str) -> float:
    x = x.dropna()
    if (x == 0).all():
        return 1.0
    return float(wilcoxon(x, alternative=alternative).pvalue)


# ------------------------------------------------------------------------------------------ main
def mean_dose(data: Path, mode: str) -> float:
    main = load(data / "flower" / "main", "flower")
    return float(main[main["mode"] == mode]["dose"].mean())


def evaluate(data: Path, out: Path) -> int:
    fl_main = load(data / "flower" / "main", "flower")
    rc_main = load(data / "reach" / "main", "reach")
    fl_front = Frontier(fl_main, {b: load(data / "flower" / f"iso_B{b}", "flower") for b in ISO_LEVELS})
    rc_front = Frontier(rc_main, {b: load(data / "reach" / f"iso_B{b}", "reach") for b in ISO_LEVELS})
    m = lambda df, mode: df[df["mode"] == mode]  # noqa: E731

    res = {}
    res["F_trem"], ex1 = fl_front.residuals(m(fl_main, "F"), "trem_um")
    res["T_trem"], ex2 = fl_front.residuals(m(fl_main, "T"), "trem_um")
    res["V_trem"], ex3 = fl_front.residuals(m(fl_main, "V"), "trem_um")
    res["F_latsd"], ex4 = fl_front.residuals(m(fl_main, "F"), "lat_sd_mm")
    res["X_latsd"], ex5 = fl_front.residuals(m(fl_main, "X"), "lat_sd_mm")
    res["F_hold"], ex6 = rc_front.residuals(m(rc_main, "F"), "hold_rms_mm")
    extrapolated = {"F": ex1 + ex4, "T": ex2, "V": ex3, "X": ex5, "F_reach": ex6}

    hyp = {
        "H1": ("F flower tremor-band displacement frontier residual < 0", res["F_trem"], "less"),
        "H2": ("T flower tremor-band displacement frontier residual < 0", res["T_trem"], "less"),
        "H3": ("F flower lateral SD frontier residual < 0", res["F_latsd"], "less"),
        "H4": ("F reach-and-hold hold RMS frontier residual < 0", res["F_hold"], "less"),
        "H5": ("F tremor residual < V tremor residual (direction alignment beyond speed scheduling)",
               res["F_trem"] - res["V_trem"], "less"),
    }
    p_raw = {k: one_sided(v[1], v[2]) for k, v in hyp.items()}
    p_holm = holm(p_raw)
    p_s1 = one_sided(res["X_latsd"], "greater")

    # Dose-matched isotropic control at F's mean damping (flower)
    dm_dir = data / "flower" / "dose_matched_F"
    dm = None
    if dm_dir.exists():
        dmi = m(load(dm_dir, "flower"), "I").set_index("run")
        f = m(fl_main, "F").set_index("run")
        dm = {"dose_F": float(f["dose"].mean()), "dose_I": float(dmi["dose"].mean())}
        for met in ("mt_s", "trem_um", "lat_sd_mm", "contacts"):
            diff = (f[met] - dmi[met]).dropna()
            p = float(wilcoxon(diff).pvalue) if (diff != 0).any() else 1.0
            dm[met] = {"F_median": float(f[met].median()), "I_median": float(dmi[met].median()),
                       "median_diff": float(diff.median()), "p_two_sided": p}

    # Null-grip descriptive control (flower)
    ng = None
    ng_dir = data / "flower" / "null_grip"
    if ng_dir.exists():
        ngd = load(ng_dir, "flower")
        ng = {mode: {k: float(m(ngd, mode)[k].median()) for k in ("mt_s", "trem_um", "lat_sd_mm", "dose")}
              for mode in sorted(set(ngd["mode"]))}

    summary = {
        "data_kind": "sil_planar",
        "disclaimer": "Software-in-the-loop simulation with a modelled operator. Not hardware data. No silicon "
                      "or physical rig has run the planar firmware.",
        "seed_note": "Confirmatory seed per docs/Planar2D.md section 6; parameters frozen on seed 1001.",
        "hypotheses": {k: {"statement": v[0], "n": int(v[1].notna().sum()),
                           "median_residual_pct": float(v[1].median()),
                           "runs_below_zero": int((v[1] < 0).sum()),
                           "p_one_sided": p_raw[k], "p_holm": p_holm[k],
                           "supported": bool(p_holm[k] < ALPHA and v[1].median() < 0)}
                       for k, v in hyp.items()},
        "sanity_S1": {"statement": "X (world-axis anisotropy) flower lateral SD frontier residual > 0",
                      "median_residual_pct": float(res["X_latsd"].median()), "p_one_sided": p_s1,
                      "passed": bool(p_s1 < ALPHA)},
        "extrapolated_trials": extrapolated,
        "flower_modes": {mode: {k: float(m(fl_main, mode)[k].median()) for k in
                                ("mt_s", "lat_sd_mm", "trem_um", "lat_hf_mm", "jerk_mps3", "contacts", "dose",
                                 "b_along", "b_across")} for mode in sorted(set(fl_main["mode"]))},
        "reach_modes": {mode: {k: float(m(rc_main, mode)[k].median()) for k in
                               ("mt_s", "hold_rms_mm", "hold_max_mm", "hold_trem_um", "dose")}
                        for mode in sorted(set(rc_main["mode"]))},
        "flower_iso_frontier": {met: fl_front.medians(met) for met in ("lat_sd_mm", "trem_um")},
        "reach_iso_frontier": {"hold_rms_mm": rc_front.medians("hold_rms_mm")},
        "dose_matched_F": dm,
        "null_grip_medians": ng,
        "pc_activation_ticks_flower": int(fl_main["pc_beta_ticks"].sum()),
    }
    out.mkdir(parents=True, exist_ok=True)
    (out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    (out / "report.md").write_text(render(summary), encoding="utf-8")
    plot(fl_main, fl_front, out / "fig_planar_frontier.png")
    print(render(summary))
    if not summary["sanity_S1"]["passed"]:
        print("SANITY CHECK S1 FAILED: fixed world-axis anisotropy is not worse than isotropic on the flower task")
        return 1
    return 0


def render(s: dict) -> str:
    L = ["# Planar (2-D) SIL evaluation", "", f"> {s['disclaimer']}", f"> {s['seed_note']}", "",
         "## Pre-registered hypotheses (one-sided paired Wilcoxon over operator seeds, Holm over H1-H5)", "",
         "| | Statement | median residual | runs < 0 | p | p (Holm) | supported |",
         "|---|---|---|---|---|---|---|"]
    for k, h in s["hypotheses"].items():
        L.append(f"| {k} | {h['statement']} | {h['median_residual_pct']:+.1f} % | {h['runs_below_zero']}/{h['n']} | "
                 f"{h['p_one_sided']:.4f} | {h['p_holm']:.4f} | {'yes' if h['supported'] else 'no'} |")
    s1 = s["sanity_S1"]
    L += ["", f"Sanity S1 ({s1['statement']}): median {s1['median_residual_pct']:+.1f} %, p = {s1['p_one_sided']:.4f}, "
              f"{'passed' if s1['passed'] else 'FAILED'}.",
          f"Trials outside the isotropic MT range (residual clamped): {s['extrapolated_trials']}.", "",
          "## Flower corridor, per-mode medians", "",
          "| Mode | MT s | lateral SD mm | tremor-band um | lateral >2 Hz mm | jerk m/s^3 | contacts | dose N*s/m | b_along | b_across |",
          "|---|---|---|---|---|---|---|---|---|---|"]
    for mode, r in s["flower_modes"].items():
        L.append(f"| {mode} | {r['mt_s']:.3f} | {r['lat_sd_mm']:.3f} | {r['trem_um']:.1f} | {r['lat_hf_mm']:.4f} | "
                 f"{r['jerk_mps3']:.2f} | {r['contacts']:.0f} | {r['dose']:.2f} | {r['b_along']:.2f} | {r['b_across']:.2f} |")
    L += ["", "## Reach-and-hold, per-mode medians", "",
          "| Mode | approach s | hold RMS mm | hold max mm | hold tremor-band um | dose N*s/m |", "|---|---|---|---|---|---|"]
    for mode, r in s["reach_modes"].items():
        L.append(f"| {mode} | {r['mt_s']:.3f} | {r['hold_rms_mm']:.3f} | {r['hold_max_mm']:.3f} | "
                 f"{r['hold_trem_um']:.1f} | {r['dose']:.2f} |")
    if s["dose_matched_F"]:
        d = s["dose_matched_F"]
        L += ["", f"## Dose-matched isotropic control (Mode I at F's mean damping, {d['dose_F']:.2f} N*s/m)", "",
              "| metric | F median | I(dose) median | median paired diff | p (two-sided) |", "|---|---|---|---|---|"]
        for met in ("mt_s", "trem_um", "lat_sd_mm", "contacts"):
            r = d[met]
            L.append(f"| {met} | {r['F_median']:.4g} | {r['I_median']:.4g} | {r['median_diff']:+.4g} | {r['p_two_sided']:.4f} |")
    if s["null_grip_medians"]:
        L += ["", "## Null-grip control (grip carries no information), medians", "",
              "| Mode | MT s | tremor-band um | lateral SD mm | dose |", "|---|---|---|---|---|"]
        for mode, r in s["null_grip_medians"].items():
            L.append(f"| {mode} | {r['mt_s']:.3f} | {r['trem_um']:.1f} | {r['lat_sd_mm']:.3f} | {r['dose']:.2f} |")
    L += ["", f"Passivity-controller activation ticks over all flower trials: {s['pc_activation_ticks_flower']}.", ""]
    return "\n".join(L)


def plot(main: pd.DataFrame, front: Frontier, path: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 2, figsize=(10, 4))
    for ax, met, lab in ((axes[0], "trem_um", "tremor-band displacement (4-20 Hz), um"),
                         (axes[1], "lat_sd_mm", "lateral error SD, mm")):
        pts = front.medians(met)
        ax.plot([p[1] for p in pts], [p[2] for p in pts], "-o", color="0.45", ms=4, label="isotropic frontier (A, I sweep)")
        for mode, mk in (("F", "s"), ("T", "^"), ("V", "D"), ("C", "v"), ("X", "x")):
            d = main[main["mode"] == mode]
            if len(d):
                ax.plot(d["mt_s"].median(), d[met].median(), mk, ms=8, label=f"mode {mode}")
        ax.set_xlabel("movement time, s")
        ax.set_ylabel(lab)
        ax.grid(alpha=0.3)
    axes[0].legend(fontsize=8)
    fig.suptitle("Planar SIL (simulated operator; not hardware data): medians over operator seeds", fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=130, metadata={"Software": None})
    plt.close(fig)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--data", type=Path, default=REPO / "telemetry" / "data_sil2d")
    ap.add_argument("--out", type=Path, default=REPO / "telemetry" / "results" / "planar")
    ap.add_argument("--print-dose", metavar="MODE")
    a = ap.parse_args(argv)
    if a.print_dose:
        print(f"{mean_dose(a.data, a.print_dose):.2f}")
        return 0
    return evaluate(a.data, a.out)


if __name__ == "__main__":
    sys.exit(main())
