# Offline multihorizon calibration

The candidate search reuses the production recorded-PWM replay. It does not change deployed profiles.
Training runs: random, circle, 5m, 10m, 15m. Regression runs: 7m, 12m, 14m, serpentine.
The regression recordings were analyzed previously and are not independent external validation.

1 fixed 10 s window(s) per training trial were used; regression uses three fixed windows per trial.
Initial linear velocity is assumed zero. Attitude, body rates and pressure initialize each window.
The objective averages normalized squared depth and body-rate RMSE equally across 1, 3, 5 and 10 s.
Depth scale: 0.5 m. Rate scale: 0.2 rad/s. These scales were fixed before scoring.
The finite candidate set replaces each CFD translation axis independently, brackets standard heave damping by 0.5 and 2, and includes the previous DFKI fit as a distinct candidate.
This is a bounded candidate calibration, not a globally optimized parameter identification.

Accuracy-selected candidate: previous_dfki_fit.
Exploratory cost-constrained candidate: None.
The P99 ceiling (0.5 ms) is independent of the strict fraction limit: fewer than 1.0% of samples may exceed the fixed 0.5 ms reference.
A null cost selection means no candidate satisfied both configured limits.
Selection was frozen in training_selection.json before regression replay.

The DFKI replay uses a 1 ms physics step. The 0.5 ms cost threshold is a model-screening target for future 2000 Hz operation, not the replay timestep.
Costs measure run_step after the first 100 steps per window, excluding startup and sensor publication.
They were collected on a shared host and do not establish full-loop 2000 Hz compliance.
No candidate has been promoted. Accurate coefficients can compensate for missing tether effects or initial velocity.

## Training

| Candidate | Objective | Depth 1 s (m) | 3 s | 5 s | 10 s | Rate 10 s x/y/z (rad/s) | Step P99 (ms) | Over 0.5 ms | Contacts |
| --- | ---: | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: |
| standard | 0.41506 | 0.01456 | 0.04192 | 0.06195 | 0.26188 | 0.2069/0.2924/0.2133 | 0.5692 | 7.15% | 0 |
| cfd | 0.41316 | 0.01483 | 0.05980 | 0.08749 | 0.24318 | 0.2069/0.2924/0.2133 | 0.5677 | 7.12% | 0 |
| cfd_x | 0.41510 | 0.01456 | 0.04192 | 0.06195 | 0.26203 | 0.2069/0.2924/0.2133 | 0.5643 | 7.08% | 0 |
| cfd_y | 0.41494 | 0.01456 | 0.04321 | 0.06081 | 0.26147 | 0.2069/0.2924/0.2133 | 0.5634 | 7.11% | 0 |
| cfd_z | 0.41398 | 0.01479 | 0.05781 | 0.08851 | 0.24662 | 0.2069/0.2924/0.2133 | 0.5685 | 7.12% | 0 |
| heave_0.5 | 0.41376 | 0.01476 | 0.05000 | 0.07481 | 0.25195 | 0.2069/0.2924/0.2133 | 0.5727 | 7.17% | 0 |
| heave_2.0 | 0.41631 | 0.01429 | 0.03595 | 0.05423 | 0.26915 | 0.2069/0.2924/0.2133 | 0.5777 | 7.23% | 0 |
| previous_dfki_fit | 0.15214 | 0.01467 | 0.05004 | 0.08422 | 0.17498 | 0.1408/0.2096/0.1535 | 0.5949 | 7.31% | 0 |

## Regression

| Candidate | Objective | Depth 1 s (m) | 3 s | 5 s | 10 s | Rate 10 s x/y/z (rad/s) | Step P99 (ms) | Over 0.5 ms | Contacts |
| --- | ---: | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: |
| standard | 0.88860 | 0.04389 | 0.11418 | 0.21631 | 0.55832 | 0.2690/0.2346/0.3124 | 0.5757 | 7.80% | 0 |
| cfd | 1.02682 | 0.06433 | 0.17037 | 0.29862 | 0.72280 | 0.2717/0.2361/0.3129 | 0.5662 | 7.71% | 42 |
| previous_dfki_fit | 0.55681 | 0.05804 | 0.14049 | 0.21148 | 0.34385 | 0.1430/0.1935/0.3008 | 0.5755 | 7.73% | 0 |

![Regression depth error](calibration-depth.svg)

## Reproduction

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 .venv/bin/python tools/calibrate_horizons.py RAW OUTPUT
.venv/bin/python tools/axis_ablation_report.py OUTPUT docx/validation/calibration
```

Raw residuals, per-step timings, candidate files, source hashes and selection checkpoint are retained in the external run directory.
Full-loop isolated timing, broader training windows, additional parameters and independent recordings remain future validation.
