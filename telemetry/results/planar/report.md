# Planar (2-D) SIL evaluation

> Software-in-the-loop simulation with a modelled operator. Not hardware data. No silicon or physical rig has run the planar firmware.
> Confirmatory seed per docs/Planar2D.md section 6; parameters frozen on seed 1001.

## Pre-registered hypotheses (one-sided paired Wilcoxon over operator seeds, Holm over H1-H5)

| | Statement | median residual | runs < 0 | p | p (Holm) | supported |
|---|---|---|---|---|---|---|
| H1 | F flower tremor-band displacement frontier residual < 0 | -6.9 % | 16/20 | 0.0004 | 0.0014 | yes |
| H2 | T flower tremor-band displacement frontier residual < 0 | -4.6 % | 19/20 | 0.0000 | 0.0000 | yes |
| H3 | F flower lateral SD frontier residual < 0 | +4.0 % | 1/20 | 1.0000 | 1.0000 | no |
| H4 | F reach-and-hold hold RMS frontier residual < 0 | +1.9 % | 9/20 | 0.4927 | 0.9854 | no |
| H5 | F tremor residual < V tremor residual (direction alignment beyond speed scheduling) | -6.4 % | 16/20 | 0.0024 | 0.0073 | yes |

Sanity S1 (X (world-axis anisotropy) flower lateral SD frontier residual > 0): median +81.8 %, p = 0.0000, passed.
Trials outside the isotropic MT range (residual clamped): {'F': 0, 'T': 0, 'V': 0, 'X': 0, 'F_reach': 0}.

## Flower corridor, per-mode medians

| Mode | MT s | lateral SD mm | tremor-band um | lateral >2 Hz mm | jerk m/s^3 | contacts | dose N*s/m | b_along | b_across |
|---|---|---|---|---|---|---|---|---|---|
| A | 5.150 | 0.512 | 87.1 | 0.1294 | 6.52 | 1 | 0.00 | 0.00 | 0.00 |
| C | 6.367 | 0.448 | 69.6 | 0.0859 | 5.52 | 0 | 8.42 | 8.42 | 8.42 |
| F | 5.822 | 0.538 | 67.8 | 0.0846 | 5.48 | 0 | 14.24 | 4.49 | 24.00 |
| I | 7.003 | 0.382 | 69.6 | 0.0770 | 5.52 | 0 | 13.00 | 13.00 | 13.00 |
| T | 6.186 | 0.465 | 67.6 | 0.0818 | 5.42 | 0 | 13.05 | 7.80 | 18.31 |
| V | 5.763 | 0.512 | 73.2 | 0.0989 | 5.57 | 0 | 4.47 | 4.47 | 4.47 |
| X | 8.048 | 0.597 | 79.5 | 0.0925 | 6.57 | 5 | 12.75 | 1.50 | 24.00 |

## Reach-and-hold, per-mode medians

| Mode | approach s | hold RMS mm | hold max mm | hold tremor-band um | dose N*s/m |
|---|---|---|---|---|---|
| A | 0.965 | 0.291 | 0.585 | 86.1 | 0.00 |
| C | 1.096 | 0.221 | 0.510 | 75.5 | 8.64 |
| F | 1.055 | 0.267 | 0.557 | 79.1 | 20.30 |
| I | 1.341 | 0.214 | 0.400 | 71.4 | 13.00 |
| T | 1.044 | 0.261 | 0.525 | 76.0 | 16.72 |
| V | 1.054 | 0.258 | 0.525 | 79.2 | 16.61 |
| X | 1.438 | 0.253 | 0.514 | 67.9 | 12.75 |

## Dose-matched isotropic control (Mode I at F's mean damping, 14.26 N*s/m)

| metric | F median | I(dose) median | median paired diff | p (two-sided) |
|---|---|---|---|---|
| mt_s | 5.822 | 7.208 | -1.648 | 0.0001 |
| trem_um | 67.83 | 69.36 | +0.1422 | 0.7841 |
| lat_sd_mm | 0.5382 | 0.3685 | +0.1425 | 0.0000 |
| contacts | 0 | 0 | +0 | 0.0050 |

## Null-grip control (grip carries no information), medians

| Mode | MT s | tremor-band um | lateral SD mm | dose |
|---|---|---|---|---|
| A | 5.355 | 66.9 | 0.601 | 0.00 |
| F | 5.930 | 50.2 | 0.659 | 14.27 |
| I | 7.025 | 53.2 | 0.471 | 13.00 |
| T | 5.970 | 53.7 | 0.605 | 9.50 |

Passivity-controller activation ticks over all flower trials: 0.
