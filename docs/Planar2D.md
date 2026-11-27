# Planar 2-D extension (CoreXY)

> **Status.** Simulation and compiled firmware only. No planar rig exists and no silicon has run the
> `SG_AXES = 2` build. Every number in section 7 is software-in-the-loop (SIL) data from a **modelled**
> operator. The study was pre-registered ([Planar2D_preregistration.md](Planar2D_preregistration.md)) and its
> files are SHA-256 pinned (`telemetry/results/planar/preregistration.json`, checked by `verify_planar.py` P12).
>
> **Verification status: SIL only.** All 1-D and 2-D results in this repository (benchmarks, stress tests,
> figures, statistics) come from software-in-the-loop simulation of the unmodified firmware control code
> against a modelled plant and a modelled operator. **None of it has been tested on physical hardware**: no
> UNO R4 WiFi, linear rail or CoreXY rig has run this code yet. Every figure carries a "SIL simulation" tag.

## 1. Starting point

Before this revision the repository was **1-D only**: `HapticEngine` (`firmware/src/admittance.h`) damps one
rail axis, `plant.h` / `operator_model.h` simulate one axis, and the firmware drives one bridge. There was no
planar mechanism, controller, simulation or analysis.

## 2. Why not "two copies of the 1-D damper"

A planar stabiliser has to separate two things the 1-D device never had to separate: the direction the
person **means** to move in, and everything else. An isotropic damper `F = -b v` slows both equally, so it buys
tremor reduction with movement time; the 1-D v3 lab already showed that no fixed or adaptive isotropic law
escapes that speed-accuracy trade-off. Fixed anisotropy (world x/y, mode X) only works if the path happens to
follow an axis. The design below aligns the anisotropy with the **estimated direction of voluntary motion**,
so motion along the intended path is nearly free and motion across it is damped, at every heading.

## 3. Mechanism: CoreXY with grounded motors

Belt coordinates `s_a = x + y`, `s_b = x - y`; Cartesian forces `F_x = F_a + F_b`, `F_y = F_a - F_b`.

* **Constant Jacobian.** No configuration-dependent kinematics, singularities or calibration in the control
  law (a five-bar or SCARA has all three).
* **Both motors are grounded**, so the moving mass is the carriage (+ gantry in y), not a motor.
* **Electrical damping is isotropic and doubled.** Each motor contributes `K_t^2/R` in belt coordinates;
  `J^T diag(b, b) J = 2b I`, so the x-y electrical damping is `2 K_t^2 / R = 28.5 N*s/m` in every direction.
  The binding passivity case is still full back-EMF cancellation at `B = 0`, where the margin is friction
  alone, in 1-D and 2-D alike (`verify_planar.py` P3); the doubled damping widens the margin for the
  passivity-controller fallback and for `K_t` over-estimation.
* **Reflected rotor inertia is isotropic** (`2 x 0.70 kg`), so the device feels the same in every direction.
* **One TB6612FNG drives both motors** from one GPT3 triangle counter (PWMA/PWMB switch about the same
  trough); one POEG group disables both outputs.

### Bill of materials (planned, not assembled)

| Part | Qty | Note |
|---|---|---|
| Arduino UNO R4 WiFi | 1 | the grant board |
| MGN12 linear rails + carriages | 3 | two Y rails, one X rail on the gantry |
| DC gearmotors (same type as the 1-D design) | 2 | grounded, one per belt |
| Quadrature encoders on belt idlers | 2 | measure belt motion, not motor shaft (no gearbox backlash in the loop) |
| GT2 belt, pulleys, idlers | 1 set | standard CoreXY routing |
| TB6612FNG dual H-bridge | 1 | both channels used |
| 12 V 3 A supply + 2 A polyfuse | 1 | |
| FSR grip sensor + op-amp path | 1 | unchanged from 1-D |
| Stylus wire-loop contact + corridor plate | 1 | contact moves to A4 |

### Pin map (`SG_AXES = 2`, `firmware/src/config.h`)

| Signal | Pin | RA4M1 | Peripheral |
|---|---|---|---|
| Belt-A encoder A/B | D3 / D2 | P105 / P104 | GPT1 (32-bit) |
| Belt-B encoder A/B | D11 / D12 | P411 / P410 | GPT6 (16-bit, extended in software) |
| PWMA / PWMB | D6 / D7 | P111 / P112 | GPT3 GTIOC3A / GTIOC3B |
| AIN1 / AIN2 | D4 / D5 | P106 / P107 | GPIO (PCNTR3) |
| BIN1 / BIN2 | D9 / D10 | P303 / P103 | GPIO (PCNTR3) |
| STBY | D8 | P304 | GPIO |
| Contact | A4 | P101 | GPT5 GTIOC5A capture |
| Grip | A1-A3 | P000/P001/P002 | OPAMP0 + AN002 (unchanged) |

Register-level detail: [HardwareFabric.md](HardwareFabric.md) section 10.

## 4. Control law (`firmware/src/planar.h`, `PlanarEngine`)

Per 2 ms tick, with belt counts latched by one ELC event:

1. **Passivity observer** in belt coordinates: the 1-D exact ZOH bound summed over both motors.
2. **Velocity**: backward difference -> 25 Hz Butterworth per axis (the 1-D filter).
3. **Tremor**: vector magnitude of the 5-25 Hz band-passed acceleration (1-D filters per axis).
4. **Voluntary velocity** `v_d`: 4 Hz 2nd-order Butterworth of the raw velocity (tremor is 4-12 Hz).
5. **Direction** `t = v_d/|v_d|`, rotated by a lead `d = tau * omega_f` that compensates the filter's
   group delay (`tau = sqrt(2)/(2 pi 4 Hz) = 56.3 ms`, `|d| <= 0.6 rad`). `omega_f` is the turning rate
   `(v_d x dv_d/dt)/|v_d|^2` low-passed at 1.5 Hz. Without that low-pass the lead differentiated the
   tremor-band wobble of `t`, rotated the low-damping axis toward the tremor velocity, and cut cross-path
   damping at 6-12 Hz from 24 to 7-16 N*s/m. Verification found this, and P7 now guards it.
6. **Confidence** `w = s^2/(s^2 + S0^2)`, `s = |v_d|`, `S0 = 15 mm/s`: at rest there is no direction, so the
   damper becomes isotropic.
7. **Damping matrix** `B = b_perp I - (b_perp - b_par') t t^T`, `b_par' = b_perp - w (b_perp - b_par)`.
   It is symmetric positive semi-definite by construction, with eigenvalues `b_par'` (along `t`) and
   `b_perp` (across).
8. **Passivity controller**: isotropic `beta` on the raw velocity when the observer goes negative; the back-EMF
   feed-forward is dropped while `beta > 0`.
9. **Actuation**: `F = -B v_f - beta v_raw` -> belt forces -> currents. If either current exceeds `i_max`,
   **both are scaled by the same factor**, so the realised force keeps the commanded direction (P9:
   direction error 7.8e-8 rad while saturated). Then per-motor back-EMF feed-forward and duty clamp.

Modes: `A` coast; `I` isotropic 13 N*s/m; `C` isotropic adaptive (the v2 law lifted to 2-D);
`X` world-axis anisotropy `diag(b_par, b_perp)` (control); `F` tangent-aligned, `b_perp = 24`;
`T` tangent-aligned with `b_perp` adapted in [12, 36] from baseline-relative grip and tremor, anisotropy withdrawn
as difficulty rises; `V` speed-scheduled **isotropic** `b_par' I` (control: same motion-state schedule as F,
no direction).

## 5. Simulation (`firmware/sim/plant2d.h`, `operator2d.h`, `planar_bench.cpp`)

* **Plant.** Carriage 0.12 kg, gantry 0.25 kg (y only), hand 0.20 kg, rotor 0.70 kg per belt -> 1.72 / 1.97 kg
  in x / y. Coulomb and viscous friction, both motors with the 1-D electrical model (voltage drive, back-EMF,
  current limit), 8 substeps per control tick, encoders quantised at 60,000 counts/m.
* **Tasks.** *Flower corridor* `r(theta) = 40 mm + 2.3 mm sin(4 theta)`, 2.70 mm wide, one CCW lap (~251 mm).
  It contains every heading, which is what separates a direction-aligned damper from fixed-axis anisotropy.
  *Reach-and-hold*: 60 mm along a per-operator random heading, then hold within 1 mm of the target for 2 s.
* **Operator.** Along the path: a velocity servo. Across the path: an equilibrium-point limb spring about the
  aim point, corrected by delayed vision. On top: 2-D tremor, signal-dependent noise, and grip (causal
  or null model). It perceives only delayed vision, proprioception and the contact buzz; `planar.h` never
  sees simulation truth (P11). It was calibrated on Mode A data of dev seed 1001 only. The model does
  **not** adapt its gains to the assistance (no McRuer-style crossover adaptation). A person might
  re-tune their visual loop under damping; this model cannot.

## 6. Verification (`telemetry/scripts/verify_planar.py`, 55 checks)

| | Check | Result |
|---|---|---|
| P1-P2 | direction LPF == `butter(2, 4 Hz)`; rate EMA; lead == filter group delay | PASS (3.6e-10 rel. error) |
| P3 | sampled-data passivity along `B`'s eigen-directions, `lambda` in [0, 36], `beta` in {0, 10} | PASS, margin 1.00 N*s/m (= friction) |
| P4 | closed loop, compliant 2-D hand, modes T/F/I/C/X: true motor work <= 0, no PC, no fault | PASS (-0.39 to -0.76 J) |
| P5 | 2.5x back-EMF over-compensation: without PC +0.32 J generated and seen by the observer; with PC <= 0.008 J | PASS |
| P6 | prescribed fast turning (3 mm circle at 3 Hz, figure-eight, zig-zag + tremor), B_max across: work <= 0 | PASS |
| P7 | F along/across damping at 12 headings with 9 Hz cross-track motion; X heading-dependent | PASS: along 2.02 (design 2.00), across 26.1 (design 24), spread 0.03 % |
| P8 | quantisation-only glides: tremor estimate < floor | PASS (0.092 < 0.25 m/s^2) |
| P9 | current limit preserves force direction | PASS (7.8e-8 rad) |
| P10 | lead halves direction error on a 40 mm circle | PASS (0.0025 vs 0.129 rad) |
| P11 | blindness of `planar.h` | PASS |
| P12 | pre-registration hashes | PASS (8 hashes) |
| P13 | GPT6 16-bit encoder extension (`firmware/src/encoder_ext.h`, shared with the firmware): 60 sweeps, 6 start offsets incl. 0/1/32767/32768/65534/65535, +-0.1 to 150 m/s with 3 Hz reversals; aliasing limit; engine with wrapped+extended counts vs true counts | PASS: 0 counts error over 47,692 wraps (peak 29,358 counts/tick, limit 32,767); +32767 exact, +32768 -> -32768; outputs bit-identical |
| P14 | force saturation, B = 36: 72 headings x 3 speeds (to 0.45 m/s) + 200 random states in all modes, PC on | PASS: direction error <= 9.8e-8 rad, max \|i\| 1.2000 A; 1600/1600 saturated diagonal ticks drive one motor only |
| P15 | tremor sweep 5-25 Hz (10 frequencies); tremor-estimate response; mode T grip steps 2/8/2/8 N; 4-tone tremor (5/11/19/25 Hz) closed loop, modes F/T/I/C | PASS: across 22.65-26.13 (design 24); estimate/ideal 0.69-0.90, monotonic; b_perp 12.8-30.1, rise 179.3 <= 240, fall 54.99 <= 55; work -0.58 to -1.29 J |
| P16 | 30 mm square of equilibrium points at 0.1 m/s, stiff hand, modes A/I/F/T/C/X; wall press (5 mm, 300 N/m) and slam (20 mm, 600 N/m), walls active, modes A/I/F/T | PASS: overshoot <= 10.0 mm, work <= 0; penetration <= coasting (press 0.26-0.37 mm, slam 1.40-1.58 mm), no contacts in the last 1 s |

P3 is an LTI argument and holds for **constant** `B` only. A rotating `B` is time-varying, which P3 does not
cover; P4-P6 cover it in the time domain, with the true motor work taken from the plant.

P13-P16 come from `firmware/sim/planar_stress.cpp`, a separate executable that includes the frozen headers
read-only. It does not use seed 2026 and does not change the pre-registered protocol; P12 still passes.
P16 includes one **negative finding**: tangent damping does not reduce corner overshoot (F 9.6 mm, T 9.3 mm,
coast 10.0 mm, isotropic 13 N*s/m 4.2 mm). The old heading stays lightly damped until the direction
estimate turns, so a stiff hand that stops at a corner overshoots almost as if the motors were coasting.
The checks bound overshoot (< 15 mm half-side) and require passivity; they do not claim an improvement.

### Figures (`python telemetry/scripts/plot_benchmarks.py --planar`, run by `run_pipeline.py`)

Written to `telemetry/results/figures/` as PNG and PDF. They are deterministic: re-rendering reproduces the
same bytes (no PDF creation date). Every figure title carries the SIL tag.

| File | Content |
|---|---|
| `fig_planar1_trajectories` | flower-corridor lap with walls (A vs F, operator 1); lateral error along the lap for A, I, F, T |
| `fig_planar2_tremor` | median displacement PSD (Welch, 100 Hz log) for A, I, F, T; per-operator tremor-band change vs A for I, C, V, X, F, T, with median movement time |
| `fig_planar3_saturation` | realised vs commanded force direction, force scale and motor currents vs motion heading at B = 36 |
| `fig_planar4_dose_matched` | F vs isotropic damping at F's mean dose (14.26 N*s/m), paired by operator: MT, tremor, lateral SD, contacts |
| `fig_planar5_stress` | measured along/across damping over 5-25 Hz; corner overshoot per mode; wall press/slam penetration |

Firmware: the `SG_AXES = 2` image compiles with 0 project warnings (66,156 B flash, 7,380 B RAM). The static
bound of the planar control ISR is 3,829 cycles, x2 for wait states = **159.5 us of the 250 us budget**.

## 7. Results (confirmatory seed 2026, 20 simulated operators)

Produced by `run_pipeline.py` after the freeze (frozen 2026-11-27 14:41:40 UTC; the first seed-2026 planar trial
was simulated after that). Full output: `telemetry/results/planar/report.md`, `summary.json`,
`fig_planar_frontier.png`. Raw trials (70 MB) are regenerated bit-identically and are git-ignored.

**Frontier residual:** a candidate's deviation from the **same operator's** isotropic speed-accuracy
frontier (Mode A plus Mode I at 12 damping levels), interpolated at the candidate's movement time. A negative
residual cannot be explained by slowing down.

| | Pre-registered hypothesis | dev-seed expectation | median residual | operators < 0 | Holm p | outcome |
|---|---|---|---|---|---|---|
| H1 | F tremor-band displacement below the frontier | likely | **-6.9 %** | 16/20 | **0.0014** | supported |
| H2 | T tremor-band displacement below the frontier | uncertain | **-4.6 %** | 19/20 | **< 0.0001** | supported |
| H3 | F lateral SD below the frontier | expected to fail | +4.0 % | 1/20 | 1.0 | not supported |
| H4 | F reach-and-hold hold RMS below the frontier | expected to fail | +1.9 % | 9/20 | 0.99 | not supported |
| H5 | F residual below V residual (alignment, not just speed scheduling) | likely | **-6.4 %** | 16/20 | **0.0073** | supported |

Sanity S1: fixed world-axis anisotropy (X) is far **worse** than isotropic on the all-headings corridor
(lateral SD +81.8 %, 5 contacts median), as expected. No trial fell outside the isotropic MT range, and the
passivity controller never activated in any flower trial.

![planar frontier](../telemetry/results/planar/fig_planar_frontier.png)

**What the tangent law buys (flower corridor, medians):**

* **Tremor at speed.** F holds the 4-20 Hz displacement to 67.8 um at 5.82 s. The isotropic sweep reaches
  that level only at about 8.3 s (between B = 20 and 28 N*s/m), so F is about 30 % faster for the same
  tremor-band displacement.
* **Dose-matched control.** Against isotropic damping at F's own mean dose (14.26 N*s/m), F is **1.65 s
  faster** (paired median, p = 0.0001) with **no difference** in tremor-band displacement (p = 0.78).
* **Alignment matters.** V applies F's speed schedule without direction. It lands on the isotropic frontier
  (73.2 um at 5.76 s), and H5 confirms the gain comes from aligning `B` with the motion.

**What it costs, stated with equal weight:**

* **Overall path accuracy is not better.** F's lateral error SD is 0.538 mm vs 0.368 mm for dose-matched
  isotropic damping (p < 0.0001), and +4.0 % above the frontier (H3 fails, as predicted). Lateral error is
  dominated by the slow (< 2 Hz) visual-correction loop. Isotropic damping slows that loop down with the hand;
  tangent damping does not, because it lets the hand move freely along the path.
* **More wall contacts than isotropic damping:** F touched the wall in 9/20 operators (mean 0.6 per lap),
  against 0/20 for dose-matched isotropic damping and for T (Mode A: 12/20, mean 0.65).
* **No benefit in reach-and-hold** (H4 fails, as predicted): while holding, speed is about 0, the confidence
  weight `w` goes to 0, and F becomes an isotropic 24 N*s/m damper. On the approach, F does no better than
  the isotropic frontier.

**Mode T** (adaptive `b_perp`, anisotropy withdrawn as difficulty rises) is the more balanced variant: below
the tremor frontier in 19/20 operators, 0 contacts, lateral SD 0.465 mm at 6.19 s (on the frontier). Under the
**null-grip** model (grip carries no information) T is no better than F (53.7 vs 50.2 um tremor band), so the
part of T's behaviour that comes from grip depends on the simulated grip-difficulty coupling being real.

**Bottom line.** In this simulation the planar law beats every isotropic damper **on one pre-registered
axis**: tremor-band displacement at matched movement time (H1, H2, H5). It does **not** beat isotropic damping
on overall path accuracy or on holding still, and the operator model cannot re-tune its gains the way a person
might. Whether the trade is worth it for a person with tremor is a question for the planned human study, not
for this simulation.

*Housekeeping disclosure:* the docstring of the hash-pinned `evaluate_planar.py` (and the seed note in
`report.md`) says the plan is in "docs/Planar2D.md section 6". The pre-registration is
`docs/Planar2D_preregistration.md`. The file was left unchanged so that P12 still verifies it.

## 8. What this does and does not show

* SIL with a modelled operator, **not tested on physical hardware**. It shows the law is implementable, passive in the tested envelope, blind to
  simulation truth, and fits the RA4M1 budget. It says nothing yet about real hands.
* The operator does not re-tune its visual loop to the assistance; a person might.
* The flower and reach tasks are two tasks. Writing, drawing or eating paths may behave differently.
* Tangent damping does not help at sharp corners (P16): isotropic damping limits overshoot better.
* The direction estimate needs about 15 mm/s of voluntary speed. Very slow, deliberate movement is damped
  isotropically by design.

## 9. Reproduce

```
python telemetry/scripts/native_build.py planar stress # /W4 (MSVC) or -Wall -Wextra; any warning fails the build
python telemetry/scripts/verify_planar.py              # 55 checks (P13-P16 run planar_stress)
python telemetry/scripts/plot_benchmarks.py --planar   # five SIL-tagged figures
python telemetry/scripts/run_pipeline.py               # everything, incl. the planar study (100 s measured)
arduino-cli compile -b arduino:renesas_uno:unor4wifi --warnings all \
    --build-property "compiler.cpp.extra_flags=-DSG_AXES=2" firmware/src
```
