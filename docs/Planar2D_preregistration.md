# Planar 2-D SIL study: pre-registration

Frozen before any planar trial was simulated with the confirmatory seed. Its SHA-256 and the SHA-256 of
every file that defines the controller, the simulated operator, the bench and the analysis are recorded in
`telemetry/results/planar/preregistration.json`. `verify_planar.py` (check P12) fails the pipeline if any of
them changes afterwards. The design rationale and the results are in `docs/Planar2D.md`.

**Scope.** This is a software-in-the-loop study with a modelled operator. It does not, and cannot, show that
the device helps a person with tremor. No silicon and no physical rig has run the planar firmware.

## 1. Development history (disclosed in full)

All tuning used development seed 1001 only (117 datasets, every manifest records `"seed": 1001`):

1. The operator model (`firmware/sim/operator2d.h`) was calibrated **on Mode A (no damping) only**:
   `g_visual` 8 -> 2 and `b_limb_n` 14 -> 20, chosen to match the 1-D Mode A cruise speed (0.050 m/s) with
   <= 1 wall contact. The 1-D visual gain made the heavier 2-D carriage oscillate at 0.5-2 Hz.
2. The reach-and-hold task was added after the flower task showed that tangent damping does not improve total
   lateral error; it tests whether the result is task-specific.
3. Mode V (speed-scheduled isotropic damping) was added as a control that separates speed scheduling from
   direction alignment.
4. Mode T was changed to read grip relative to a slow personal baseline and to withdraw anisotropy as
   difficulty rises.
5. **A defect was found and fixed by verification, not by the outcome data:** the lead compensator
   differentiated the tremor-band wobble of the direction estimate and cut the cross-path damping at 6-12 Hz
   from 24 to 7-16 N*s/m. The turning rate is now low-passed at 1.5 Hz (`PLANAR_DIR_RATE_ALPHA`); check P7
   in `verify_planar.py` measures cross-path damping in the tremor band at 12 headings.
6. The endpoints below were chosen **after** seeing the dev-seed results. The confirmatory seed is the only
   independent test.
7. The two per-axis loops in `PlanarEngine` were rewritten as a force-inlined helper called twice, so that
   the RA4M1 static cycle bound (which charges every loop 16 iterations) is no longer inflated 8x
   (7,123 -> 3,826 cycles before the x2 wait-state factor). Trial CSVs before and after are byte-identical.

Dev-seed results (10 operators) that motivated the hypotheses, as frontier residuals vs. the isotropic sweep:
F tremor-band displacement -9.7 % (8/10 below), F lateral SD +5.2 % (0/10 below), F reach hold RMS +3.2 %
(4/10 below), F minus V tremor residual -7.0 % (8/10). At equal dose, F was 1.59 s faster than isotropic
damping with equal tremor-band displacement and 0.16 mm worse lateral SD.

## 2. Frozen design

`firmware/src/config.h`, planar block (hashed as extracted `#define PLANAR_*` lines):
`PLANAR_B_PAR 1.5`, `PLANAR_B_PERP_FIXED 24`, `PLANAR_B_PERP_MIN 12`, `PLANAR_B_PERP_MAX 36`,
`PLANAR_B_ISO_FIXED 13`, `PLANAR_B_MAX 36`, `PLANAR_DIR_SPEED0 0.015`, `PLANAR_DIR_LEAD_S 0.0563`,
`PLANAR_DIR_LEAD_MAX 0.6`, `PLANAR_DIR_RATE_ALPHA 0.018672`, `PLANAR_VEL_DEADBAND 0.004`,
grip-baseline EMAs 30 s up / 1 s down. Operator model as committed in `operator2d.h`.

## 3. Data (confirmatory)

`planar_bench --seed 2026 --runs 20` (20 simulated operators; n raised from 10 because dev H1 had p = 0.053
at n = 10):

| dataset | task | modes | extra |
|---|---|---|---|
| `flower/main` | flower | A I C X F T V | |
| `flower/iso_B{b}` | flower | I | `--b-iso b`, b in {1, 2, 3, 4.5, 6, 8, 10, 13, 16, 20, 28, 36} |
| `flower/dose_matched_F` | flower | I | `--b-iso` = F's mean dose in `flower/main`, 2 decimals |
| `flower/null_grip` | flower | A I F T | `--grip null` |
| `reach/main` | reach | A I C X F T V | |
| `reach/iso_B{b}` | reach | I | as above |

## 4. Metrics (implemented in `telemetry/scripts/evaluate_planar.py`)

- Flower: movement time (one lap); lateral error SD; **tremor-band displacement** = RMS of the 4-20 Hz
  zero-phase 2nd-order Butterworth band-pass of x and y (um); lateral error SD above 2 Hz; RMS jerk; contacts.
- Reach: approach time (first entry within 1 mm); hold RMS distance to target from entry + 0.3 s.
- **Frontier residual** of a candidate trial: % deviation of the metric from that operator's isotropic
  frontier (Mode A and the I sweep) linearly interpolated at the candidate's movement time.

## 5. Hypotheses and decision rule

One-sided paired Wilcoxon signed-rank over the 20 operators; Holm correction over H1-H5; alpha 0.05.
A hypothesis is **supported** only if Holm p < 0.05 and the median residual is negative.

| | Hypothesis | dev-seed expectation |
|---|---|---|
| H1 | F flower tremor-band residual < 0 | likely |
| H2 | T flower tremor-band residual < 0 | uncertain |
| H3 | F flower lateral SD residual < 0 | expected to FAIL |
| H4 | F reach hold RMS residual < 0 | expected to FAIL |
| H5 | F tremor residual < V tremor residual | likely |

Sanity S1 (not in the family): X lateral SD residual > 0. If S1 fails, the pipeline fails.

Reported regardless of outcome: every hypothesis row, the dose-matched comparison, the null-grip medians,
all per-mode medians, the number of trials whose MT lies outside the isotropic sweep.

**What would count as "beats isotropic planar damping":** H1 supported. Stated in advance: even then, the
claim is limited to tremor-band displacement at matched speed in simulation. If H3 fails as expected, the
tangent law does **not** improve overall path accuracy, and the documentation must say so.
