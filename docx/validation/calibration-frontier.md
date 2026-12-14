# Training accuracy and computation frontier

`tools/calibration_frontier.py` reads one training-only archive and recomputes
both accuracy and computation statistics from the same recorded windows. It
rejects an input containing regression results, mismatched candidate windows
or physics time steps, missing timing samples, missing software versions and
stored summaries inconsistent with those samples. The five assigned training
trials and the original multi-horizon objective are checked by
`tools.score_real2sim`.

The x-axis is P99 `run_step` computation time in milliseconds. The y-axis is
the normalized training objective. Lower is better on both axes. A point is on
the two-dimensional Pareto frontier when no other candidate is at least as
good on both axes and better on one. Identical points are both non-dominated.
The third recorded quantity, the fraction of steps exceeding 0.5 ms, is applied
separately as a gate. A candidate passes only when P99 is at most 0.5 ms and
strictly fewer than 1% of steps exceed 0.5 ms. The lowest training objective
among passing candidates is reported, or `null` when none passes. No profile
is promoted.

The `run2` archive used one training window each from random, circle, 5m, 10m
and 15m. It measured unpaced offline `run_step` calls at 1 ms physics time
steps on a shared host and excluded the first 100 calls per window. Startup,
sensor publication, SITL, transfer latency, completion lateness, wall RTF and
full-loop deadlines are not measured by this record. The 0.5 ms budget is a
separate target and does not alter the recorded 1 ms physics time step. A
passing result cannot establish closed-loop or hard real-time performance.
The normalized objective uses pressure-derived relative depth and body rates,
not full position, linear velocity or attitude.

The original shared-host `run2` screen recorded no feasible candidate. The
later isolated feature-cost study is a different experiment with its own timing
conditions and candidate set. Do not pool it with this screen.

## Reproduction

Run after other timing measurements have finished. Use an unused output path.

```bash
cd /home/khm/UUV-SIM/main
archive=/home/khm/UUV-SIM/stage2-ff51c74/calibration/run2
output=/home/khm/UUV-SIM/stage3-cpu-b9e6db6/calibration-frontier
.venv/bin/python -m tools.calibration_frontier "$archive/training_selection.json" "$output"
```

`frontier.csv` contains each candidate and both frontier flags.
`frontier.json` records the input hash, archived dependency versions, profile
hashes, timing scope, source implementation metadata, thresholds and missing
metrics. The tool reads the adjacent `implementation.json` when present. Its
recorded revision and working-tree state describe the measurement source. The
current checkout is not substituted if that file is missing. `frontier.svg`
plots the training objective against P99, marking budget-pass and fail points.
Its blue line joins the two-axis frontier. Candidate names and exact values are
available in each SVG point title and in the CSV.
