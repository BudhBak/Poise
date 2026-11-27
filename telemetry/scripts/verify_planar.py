"""Planar (2-D CoreXY) control verification. Every verdict is computed; exits 1 on any FAIL.

 P1  Direction-filter coefficients PARSED from firmware/src/planar.h vs. scipy.signal.butter(2, 4 Hz, fs 500)
 P2  Turning-rate EMA in config.h vs. 1 - exp(-2 pi f_c T)
 P3  Sampled-data passivity (generalised Colgate & Schenkel 1997) of the planar chain. For a CONSTANT
     symmetric B the x-y loop decouples along B's eigenvectors, so the scalar condition applies to every
     eigenvalue in [0, PLANAR_B_MAX] with the CoreXY electrical damping 2 K_t^2 / R and the x-y friction.
     A rotating B is time-varying and NOT covered by this LTI argument; P4-P6 cover it in the time domain.
 P4  Closed loop, compliant 2-D hand, every planar mode: true motor work <= 0, no PC activity, no fault
 P5  Deliberately active configuration (2.5x back-EMF over-compensation): without the PC the device
     generates energy and the observer sees it; with the PC the generated energy stays below 0.02 J
 P6  Prescribed fast turning (3 mm circle at 3 Hz, figure-eight, zig-zag + tremor) with B_max across the
     path and the direction estimate rotating fastest: true motor work <= 0
 P7  Heading invariance: mode F along/across damping at 12 headings (9 Hz cross-track oscillation) matches
     the design within 15 % with < 2 % spread; mode X is heading-dependent (control for the test)
 P8  Quantisation-only glides at 6 headings x 5 speeds: tremor estimate stays below TREMOR_RMS_FLOOR
 P9  Current limit scales both belt currents uniformly: realised x-y force direction error < 1e-4 rad
 P10 Lead compensation reduces the direction error on a 40 mm circle by >= 2x
 P11 Blindness: planar.h includes only config.h / admittance.h and names no simulation-only quantity
 P12 Pre-registration integrity: SHA-256 of the pre-registration and of every frozen file (controller,
     operator, plant, bench, analysis, PLANAR_* defines) equals telemetry/results/planar/preregistration.json
 Stress and edge cases (firmware/sim/planar_stress.cpp; uses the frozen headers read-only, never seed 2026):
 P13 GPT166 16-bit encoder extension (firmware/src/encoder_ext.h, the code the firmware runs): exact across
     65535 <-> 0 wraps for 60 sweeps up to 150 m/s with reversals; +32767 exact and +32768 aliasing (the
     documented limit); engine fed extended counts is bit-identical to the engine fed true counts
 P14 Force saturation under extreme diagonal loads: realised x-y force direction error < 1e-4 rad and both
     currents <= i_max, every 5 deg x 3 speeds and 200 random states in every mode; pure-diagonal headings
     load exactly one motor (CoreXY)
 P15 Tremor sweep 5-25 Hz: cross-path damping within 15 % of b_perp at every frequency; tremor estimate
     increases monotonically and stays within [0.6, 1.05] x the ideal band acceleration; grip step transients
     in mode T respect the slew limits and the [PERP_MIN, PERP_MAX] range; 4-tone tremor closed loop passive
 P16 Corner and wall stability: 30 mm square of equilibrium points at 0.1 m/s with a stiff, lightly damped
     hand (motor work <= 0, no fault, overshoot bounded by the half-side); wall press and wall slam with the
     corridor walls active (motor work <= 0, no fault, no chatter in the last second, and penetration no
     deeper than with the motors coasting, since a passive damper cannot add impact energy)

Freeze (once, before the confirmatory seed is run):  python verify_planar.py --freeze

Usage:  python verify_planar.py [--json telemetry/results/planar/verification.json] [--freeze]
"""
from __future__ import annotations

import argparse
import datetime
import hashlib
import json
import math
import re
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
from scipy import signal

SCRIPT_DIR = Path(__file__).resolve().parent
REPO = SCRIPT_DIR.parents[1]
PLANAR_H = REPO / "firmware" / "src" / "planar.h"
CONFIG_H = REPO / "firmware" / "src" / "config.h"
ADMITTANCE_H = REPO / "firmware" / "src" / "admittance.h"
BENCH = REPO / "firmware" / "sim" / "build" / ("planar_bench.exe" if sys.platform == "win32" else "planar_bench")
STRESS = REPO / "firmware" / "sim" / "build" / ("planar_stress.exe" if sys.platform == "win32" else "planar_stress")
STRESS_JSON = REPO / "telemetry" / "results" / "planar" / "stress.json"
PREREG = REPO / "telemetry" / "results" / "planar" / "preregistration.json"
FROZEN = ["docs/Planar2D_preregistration.md", "firmware/src/planar.h", "firmware/src/admittance.h",
          "firmware/sim/operator2d.h", "firmware/sim/plant2d.h", "firmware/sim/planar_bench.cpp",
          "telemetry/scripts/evaluate_planar.py"]
FS = 500.0
T = 1.0 / FS
RESULTS: list[dict] = []


def check(name: str, passed: bool, detail: str) -> bool:
    RESULTS.append({"check": name, "pass": bool(passed), "detail": detail})
    print(f"  [{'PASS' if passed else 'FAIL'}] {name}: {detail}")
    return bool(passed)


def floats(path: Path, pattern: str) -> dict[str, float]:
    return {m.group(1): float(m.group(2)) for m in re.finditer(pattern, path.read_text(encoding="utf-8"))}


def config_define(name: str) -> float:
    m = re.search(rf"#define\s+{name}\s+([-+0-9.eE]+)f?", CONFIG_H.read_text(encoding="utf-8"))
    if not m:
        raise SystemExit(f"{name} not found in config.h")
    return float(m.group(1))


def p1_p2() -> None:
    print("P1-P2 Direction filter and turning-rate EMA")
    c = floats(PLANAR_H, r"\b(DIR_[AB][0-2])\s*=\s*([-+0-9.eE]+)f")
    b, a = signal.butter(2, 4.0, btype="low", fs=FS)
    fw_b = np.array([c["DIR_B0"], c["DIR_B1"], c["DIR_B2"]])
    fw_a = np.array([1.0, c["DIR_A1"], c["DIR_A2"]])
    err = max(np.max(np.abs(fw_b - b) / np.abs(b)), np.max(np.abs(fw_a[1:] - a[1:]) / np.abs(a[1:])))
    check("P1 direction LPF == butter(2, 4 Hz, fs 500)", err < 1e-6, f"max relative coefficient error {err:.2e}")
    alpha = config_define("PLANAR_DIR_RATE_ALPHA")
    want = 1.0 - math.exp(-2 * math.pi * 1.5 * T)
    check("P2 PLANAR_DIR_RATE_ALPHA == 1 - exp(-2 pi 1.5 Hz T)", abs(alpha - want) / want < 1e-4,
          f"{alpha:.6f} vs {want:.6f}")
    lead = config_define("PLANAR_DIR_LEAD_S")
    gd = math.sqrt(2) / (2 * math.pi * 4.0)
    check("P2 PLANAR_DIR_LEAD_S == low-frequency group delay of the direction LPF", abs(lead - gd) < 1e-4,
          f"{lead:.4f} s vs sqrt(2)/(2 pi 4 Hz) = {gd:.4f} s")


def b_required(h_of_z, theta: np.ndarray) -> float:
    z = np.exp(1j * theta)
    return float(np.max(T / (2 * (1 - np.cos(theta))) * np.real((1 - 1 / z) * h_of_z(z))))


def p3_passivity(cfg: dict) -> dict:
    print("\nP3 Sampled-data passivity along B's eigen-directions (constant B)")
    lp = floats(ADMITTANCE_H, r"\b(LP_[AB][0-2])\s*=\s*([-+0-9.eE]+)f")
    theta = np.linspace(1e-4, np.pi, 40000)
    _, L = signal.freqz([lp["LP_B0"], lp["LP_B1"], lp["LP_B2"]], [1.0, lp["LP_A1"], lp["LP_A2"]], worN=theta)
    b_emf = 2.0 * cfg["motor_kt_eff"] ** 2 / cfg["motor_r"]
    b_phys = cfg["b_friction_xy"] + b_emf
    worst, at = -1e9, None
    for lam in np.linspace(0.0, cfg["b_max"], 49):
        for beta in (0.0, cfg["pc_beta_max"]):
            req = b_required(lambda z: (lam - b_emf) * (1 - 1 / z) / T * L + beta * (1 - 1 / z) / T, theta)
            if req - b_phys > worst:
                worst, at = req - b_phys, (lam, beta, req)
    ok = check("P3 every eigenvalue in [0, PLANAR_B_MAX], beta in {0, beta_max}, with per-motor back-EMF compensation",
               worst < 0, f"x-y electrical damping 2 Kt^2/R = {b_emf:.2f}, b_phys = {b_phys:.2f} N*s/m; worst b_req "
               f"{at[2]:.2f} at lambda = {at[0]:.1f}, beta = {at[1]:.0f}; margin {-worst:.2f} N*s/m")
    fb = b_required(lambda z: (1 - 1 / z) / T * (cfg["b_max"] * L + cfg["pc_beta_max"]), theta)
    check("P3 PC fallback (feed-forward dropped while beta > 0) is passive", fb < b_phys,
          f"b_req = {fb:.2f} < b_phys = {b_phys:.2f} N*s/m")
    e1 = cfg["motor_kt_eff"] ** 2 / cfg["motor_r"]
    w1 = max(b_required(lambda z: (cfg["b_max"] - e1) * (1 - 1 / z) / T * L + beta * (1 - 1 / z) / T, theta)
             for beta in (0.0, cfg["pc_beta_max"])) - (cfg["b_friction_xy"] + e1)
    print(f"  [INFO] the same law with the 1-D electrical damping K_t^2/R = {e1:.2f} N*s/m at lambda = PLANAR_B_MAX: "
          f"margin {-w1:+.2f} N*s/m -> {'passive' if w1 < 0 else 'NOT passive'}. The binding case is lambda = 0 (full "
          f"back-EMF cancellation), where the margin is the friction alone in 1-D and 2-D alike; the doubled "
          f"electrical damping widens the margin for the PC fallback and for K_t over-estimation, not at lambda = 0")
    return {"b_emf_xy": b_emf, "b_phys_xy": b_phys, "margin": -worst, "fallback_b_req": fb, "pass": ok}


def p4_to_p10(v: dict, cfg: dict) -> None:
    print("\nP4-P6 Time-domain passivity (planar_bench --verify; true motor work from the plant)")
    cl = v["closed_loop"]
    for k in ("nominal_T", "nominal_F_bmax", "nominal_I_bmax", "nominal_C", "nominal_X"):
        r = cl[k]
        check(f"P4 {k}: true motor work <= 0, no PC activity, no fault",
              r["true_motor_work_j"] <= 0 and r["pc_ticks"] == 0 and r["fault"] == 0,
              f"work {r['true_motor_work_j']:+.4f} J, pc_ticks {r['pc_ticks']}, fault {r['fault']}, "
              f"max speed {r['max_speed']:.3f} m/s")
    for m in ("F", "I"):
        a, b = cl[f"active_{m}_no_pc"], cl[f"active_{m}_pc"]
        track = abs(a["observer_min_j"] + a["true_motor_work_j"]) <= 0.1 * abs(a["true_motor_work_j"])
        check(f"P5 active {m} without PC generates energy and the observer measures it",
              a["true_motor_work_j"] > 0.05 and track,
              f"true work {a['true_motor_work_j']:+.4f} J, observer min {a['observer_min_j']:+.4f} J")
        check(f"P5 active {m} with PC: generated energy bounded (< 0.02 J), no fault",
              b["true_motor_work_j"] < 0.02 and b["fault"] == 0 and b["pc_ticks"] > 0,
              f"true work {b['true_motor_work_j']:+.4f} J, observer min {b['observer_min_j']:+.4f} J, "
              f"pc_ticks {b['pc_ticks']}")
    for k, r in v["turning"].items():
        check(f"P6 turning {k}: true motor work <= 0", r["true_motor_work_j"] <= 0,
              f"work {r['true_motor_work_j']:+.4f} J, observer min {r['observer_min_j']:+.4f} J, pc_ticks {r['pc_ticks']}")

    print("\nP7 Heading invariance (9 Hz cross-track oscillation on a 0.10 m/s glide)")
    s2, s02 = 0.10 ** 2, cfg["dir_speed0"] ** 2
    w = s2 / (s2 + s02)
    along_want = cfg["b_perp_fixed"] - w * (cfg["b_perp_fixed"] - cfg["b_par"])
    F = [h for h in v["heading"] if h["mode"] == "F"]
    X = [h for h in v["heading"] if h["mode"] == "X"]
    al, ac = np.array([h["b_along"] for h in F]), np.array([h["b_across"] for h in F])
    check("P7 F along-path damping == b_perp - w (b_perp - b_par) at every heading (+-15 %)",
          np.all(np.abs(al - along_want) <= 0.15 * along_want),
          f"measured {al.min():.2f}..{al.max():.2f}, design {along_want:.2f} N*s/m")
    check("P7 F cross-path damping == b_perp at every heading, including the tremor band (+-15 %)",
          np.all(np.abs(ac - cfg["b_perp_fixed"]) <= 0.15 * cfg["b_perp_fixed"]),
          f"measured {ac.min():.2f}..{ac.max():.2f}, design {cfg['b_perp_fixed']:.2f} N*s/m")
    spread = max((al.max() - al.min()) / al.mean(), (ac.max() - ac.min()) / ac.mean())
    check("P7 F damping spread over headings < 2 %", spread < 0.02, f"spread {100 * spread:.3f} %")
    xa = np.array([h["b_across"] for h in X])
    check("P7 control: X cross-path damping depends on heading (test can detect anisotropy)",
          (xa.max() - xa.min()) / xa.max() > 0.5, f"X across {xa.min():.2f}..{xa.max():.2f} N*s/m")

    print("\nP8-P10")
    floor = cfg["tremor_floor"]
    q = v["quantisation_worst_tremor_rms"]
    check("P8 quantisation-only glides stay below TREMOR_RMS_FLOOR", q < floor, f"worst {q:.4f} < floor {floor} m/s^2")
    sat = v["saturation"]
    check("P9 current limit preserves x-y force direction", sat["saturated_ticks"] > 0 and
          sat["worst_force_direction_error_rad"] < 1e-4,
          f"{sat['saturated_ticks']} saturated ticks, worst direction error {sat['worst_force_direction_error_rad']:.2e} rad")
    c = v["circle_dir_err_rad"]
    check("P10 lead compensation halves the direction error on a 40 mm circle at 0.09 m/s",
          c["lead"] <= 0.5 * c["no_lead"], f"{c['lead']:.4f} rad with lead vs {c['no_lead']:.4f} rad without")


def p11_blindness() -> None:
    print("\nP11 Blindness of the planar law")
    text = PLANAR_H.read_text(encoding="utf-8")
    code = re.sub(r"//[^\n]*", "", text)
    includes = re.findall(r'#include\s+[<"]([^>"]+)[>"]', text)
    check("P11 planar.h includes only firmware headers / libc", set(includes) <= {"config.h", "admittance.h", "stdint.h",
                                                                                 "math.h"}, f"includes {includes}")
    banned = [r"Plant", r"Operator", r"lat_err", r"lateral", r"corridor", r"theta_unwrapped", r"target_?[xy]\b",
              r"targetX", r"radius", r"lobe", r"reach", r"HandInput", r"\btrue_", r"grip_true", r"entry_tick"]
    hits = [b for b in banned if re.search(b, code, re.IGNORECASE)]
    check("P11 planar.h code (comments stripped) names no simulation-only quantity", not hits,
          f"hits: {hits}" if hits else f"none of {len(banned)} banned tokens")


def _sha(data: bytes) -> str:
    return hashlib.sha256(data.replace(b"\r\n", b"\n")).hexdigest()


def frozen_hashes() -> dict[str, str]:
    h = {f: _sha((REPO / f).read_bytes()) for f in FROZEN}
    defines = [ln.strip() for ln in CONFIG_H.read_text(encoding="utf-8").splitlines() if ln.startswith("#define PLANAR_")]
    h["firmware/src/config.h#PLANAR_defines"] = _sha("\n".join(defines).encode("utf-8"))
    return h


def freeze() -> int:
    if PREREG.exists():
        raise SystemExit(f"{PREREG} exists: the study is already frozen (delete it only to start a NEW study)")
    PREREG.parent.mkdir(parents=True, exist_ok=True)
    rec = {"frozen_utc": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
           "confirmatory_seed": 2026, "operators": 20, "sha256_lf_normalised": frozen_hashes()}
    PREREG.write_text(json.dumps(rec, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(rec, indent=2))
    return 0


def p12_prereg() -> None:
    print("\nP12 Pre-registration integrity")
    if not PREREG.exists():
        check("P12 pre-registration record present", False, f"{PREREG} missing (run --freeze before the confirmatory seed)")
        return
    rec = json.loads(PREREG.read_text(encoding="utf-8"))["sha256_lf_normalised"]
    now = frozen_hashes()
    changed = sorted(k for k in set(rec) | set(now) if rec.get(k) != now.get(k))
    check("P12 frozen files unchanged since the pre-registration", not changed,
          f"changed: {changed}" if changed else f"{len(now)} hashes match")


def p13_to_p16(st: dict, cfg: dict) -> dict:
    print("\nP13 16-bit encoder extension (GPT166)")
    e = st["encoder"]
    sw = e["sweeps"]
    within = all(x["counts_per_tick_max"] < 32767.5 for x in sw)
    check("P13 60 sweeps (6 start offsets incl. 0/1/32767/32768/65534/65535, +-0.1..150 m/s, 3 Hz reversals) exact",
          within and e["worst_sweep_error"] == 0 and min(x["wraps"] for x in sw) >= 1,
          f"worst error {e['worst_sweep_error']} counts over {sum(x['wraps'] for x in sw)} wrap crossings; peak "
          f"{max(x['counts_per_tick_max'] for x in sw):.0f} counts/tick (limit 32767; VEL_FAULT = 60 counts/tick)")
    check("P13 aliasing limit: +32767 counts in one update exact, +32768 aliases to -32768 (documented bound)",
          e["step_plus_32767"] == 32767 and e["step_plus_32768"] == -32768,
          f"+32767 -> {e['step_plus_32767']}, +32768 -> {e['step_plus_32768']}")
    q = e["engine_equivalence"]
    check("P13 PlanarEngine fed wrapped+extended belt-B counts == fed true counts (bit-identical)",
          q["wraps"] >= 1 and q["max_abs_output_diff"] == 0 and q["fault_true"] == q["fault_ext"] == 0,
          f"{q['wraps']} wrap(s), max output difference {q['max_abs_output_diff']}")

    print("\nP14 Force saturation under extreme diagonal loads")
    sa = st["saturation"]
    imax = sa["i_max"] * (1 + 1e-6)
    check("P14 sweep (72 headings x 3 speeds, B = B_max): direction preserved, |i| <= i_max",
          sa["saturated_ticks"] > 0 and sa["worst_direction_error_rad"] < 1e-4 and sa["worst_abs_current"] <= imax,
          f"{sa['saturated_ticks']} saturated ticks, worst direction error {sa['worst_direction_error_rad']:.1e} rad, "
          f"max |i| {sa['worst_abs_current']:.6f} A (i_max {sa['i_max']:.2f})")
    check("P14 pure-diagonal loads drive exactly one motor (the other carries no current)",
          sa["diagonal_saturated_ticks"] > 0 and sa["diagonal_single_motor_ticks"] == sa["diagonal_saturated_ticks"],
          f"{sa['diagonal_single_motor_ticks']}/{sa['diagonal_saturated_ticks']} saturated diagonal ticks single-motor")
    check("P14 200 random states, all modes, PC on, random grip: direction preserved, |i| <= i_max",
          sa["random_saturated_ticks"] > 0 and sa["random_worst_direction_error_rad"] < 1e-4 and
          sa["random_worst_abs_current"] <= imax,
          f"{sa['random_saturated_ticks']} saturated ticks, worst {sa['random_worst_direction_error_rad']:.1e} rad")

    print("\nP15 Tremor sweep 5-25 Hz, grip transients, multi-tone closed loop")
    F = [t for t in st["tremor_sweep"] if t["mode"] == "F"]
    ac = np.array([t["b_across"] for t in F])
    check("P15 F cross-path damping within 15 % of b_perp at 5, 6, 8, 10, 12, 15, 18, 20, 22, 25 Hz",
          bool(np.all(np.abs(ac - cfg["b_perp_fixed"]) <= 0.15 * cfg["b_perp_fixed"])),
          f"{ac.min():.2f}..{ac.max():.2f} N*s/m (design {cfg['b_perp_fixed']:.0f})")
    f = np.array([t["freq_hz"] for t in F])
    tr = np.array([t["tremor_rms"] for t in F])
    ideal = 2 * np.pi * f * 0.010 / np.sqrt(2)
    ratio = tr / ideal
    check("P15 tremor estimate rises monotonically over 5-25 Hz and tracks the band acceleration (0.6-1.05x)",
          bool(np.all(np.diff(tr) > 0) and np.all((ratio >= 0.6) & (ratio <= 1.05))),
          f"estimate/ideal {ratio.min():.2f}..{ratio.max():.2f}")
    g = st["grip_steps"]
    lo, hi = config_define("PLANAR_B_PERP_MIN"), config_define("PLANAR_B_PERP_MAX")
    att, rel = config_define("DAMPING_SLEW_ATTACK"), config_define("DAMPING_SLEW_RELEASE")
    b = g["b_end_of_phase"]
    check("P15 mode T grip steps 2 -> 8 -> 2 -> 8 N: b_perp in range, slew limits respected, responds both ways",
          lo - 1e-3 <= g["b_perp_min"] and g["b_perp_max"] <= hi + 1e-3 and g["max_rise_per_s"] <= att * 1.001 and
          g["max_fall_per_s"] <= rel * 1.001 and b[1] > b[0] + 10 and b[2] < b[1] - 10 and g["fault"] == 0,
          f"b_perp {g['b_perp_min']:.2f}..{g['b_perp_max']:.2f} (range {lo:.0f}..{hi:.0f}); max rise "
          f"{g['max_rise_per_s']:.1f} <= {att:.0f}, max fall {g['max_fall_per_s']:.2f} <= {rel:.0f} N*s/m/s; "
          f"end of phases {', '.join(f'{x:.1f}' for x in b)}")
    for r in st["closed_loop_multitone"]:
        check(f"P15 closed loop, 4-tone tremor (5/11/19/25 Hz) + grip square wave, mode {r['mode']}: passive",
              r["true_motor_work_j"] <= 0 and r["fault"] == 0,
              f"work {r['true_motor_work_j']:+.3f} J, PC activations {r['pc_activations']}, "
              f"max speed {r['max_speed']:.3f} m/s")

    print("\nP16 Corner overshoot and wall contact")
    corners = {r["mode"]: r for r in st["corners"]}
    for m, r in corners.items():
        check(f"P16 30 mm square corners, mode {m}: passive, no fault, overshoot < half-side (15 mm)",
              r["true_motor_work_j"] <= 0 and r["fault"] == 0 and max(r["overshoot_m"]) < 0.015,
              f"overshoot {', '.join(f'{1000 * x:.1f}' for x in r['overshoot_m'])} mm, work "
              f"{r['true_motor_work_j']:+.3f} J")
    oa, oi = max(corners["A"]["overshoot_m"]), max(corners["I"]["overshoot_m"])
    of_, ot = max(corners["F"]["overshoot_m"]), max(corners["T"]["overshoot_m"])
    print(f"  [INFO] worst corner overshoot: coast {1000 * oa:.1f} mm, isotropic {1000 * oi:.1f} mm, tangent F "
          f"{1000 * of_:.1f} mm, T {1000 * ot:.1f} mm. Tangent damping does NOT reduce corner overshoot: the old "
          f"heading stays lightly damped until the direction estimate turns (documented limitation).")
    walls = st["walls"]
    coast = {w["scenario"]: w["max_penetration_m"] for w in walls if w["mode"] == "A"}
    for w in walls:
        ok = (w["true_motor_work_j"] <= 0 and w["fault"] == 0 and w["contact_events_last_1s"] == 0 and
              w["max_penetration_m"] <= coast[w["scenario"]] * (1 + 1e-9))
        check(f"P16 wall {w['scenario']}, mode {w['mode']}: passive, no chatter, penetration <= coasting",
              ok, f"penetration {1000 * w['max_penetration_m']:.3f} mm (coast {1000 * coast[w['scenario']]:.3f}), "
              f"contacts {w['contact_events']} (last 1 s: {w['contact_events_last_1s']}), "
              f"work {w['true_motor_work_j']:+.4f} J")
    return {"corner_worst_overshoot_m": {"A": oa, "I": oi, "F": of_, "T": ot}}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--json", type=Path, default=REPO / "telemetry" / "results" / "planar" / "verification.json")
    ap.add_argument("--freeze", action="store_true", help="record the pre-registration hashes (once)")
    args = ap.parse_args(argv)
    if args.freeze:
        return freeze()
    if not BENCH.exists():
        raise SystemExit(f"{BENCH} missing: run native_build.py planar")
    with tempfile.TemporaryDirectory() as td:
        out = Path(td) / "v.json"
        r = subprocess.run([str(BENCH), "--verify", str(out)], capture_output=True, text=True)
        if r.returncode != 0:
            raise SystemExit(f"planar_bench --verify failed:\n{r.stdout}\n{r.stderr}")
        v = json.loads(out.read_text(encoding="utf-8"))
    if not STRESS.exists():
        raise SystemExit(f"{STRESS} missing: run native_build.py stress")
    STRESS_JSON.parent.mkdir(parents=True, exist_ok=True)
    r = subprocess.run([str(STRESS), "--json", str(STRESS_JSON)], capture_output=True, text=True)
    if r.returncode != 0:
        raise SystemExit(f"planar_stress failed:\n{r.stdout}\n{r.stderr}")
    st = json.loads(STRESS_JSON.read_text(encoding="utf-8"))
    cfg = v["config"]
    print("SymbioGrip planar verification")
    p1_p2()
    pas = p3_passivity(cfg)
    p4_to_p10(v, cfg)
    p11_blindness()
    p12_prereg()
    stress = p13_to_p16(st, cfg)
    n_fail = sum(1 for r in RESULTS if not r["pass"])
    print(f"\nSummary: {len(RESULTS) - n_fail}/{len(RESULTS)} planar checks passed")
    args.json.parent.mkdir(parents=True, exist_ok=True)
    args.json.write_text(json.dumps({"checks": RESULTS, "passivity": pas, "stress_summary": stress, "bench": v}, indent=2) + "\n", encoding="utf-8")
    print(f"[verify_planar] wrote {args.json}")
    return 0 if n_fail == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
