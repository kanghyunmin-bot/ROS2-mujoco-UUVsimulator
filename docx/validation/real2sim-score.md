# Frozen Real2Sim scoring from archived windows

`tools/score_real2sim.py` re-scores the archived `calibration/run2` summaries
without rerunning the simulator or changing any deployed profile. It performs
selection and regression evaluation as separate commands. The selection input
must contain training windows and must not contain a `regression` section. The
evaluation verifies the training content hash, profile hashes, scene-config
hash, engine, candidate scores, selected name, window identities and disjoint
recording hashes. The hashes verify consistency with the archived manifest.
The tool does not independently hash the source bags or profile files.

The prespecified score has equal weight for each of the 1, 3, 5 and 10 s
horizons. Within each horizon, relative-depth RMSE is normalized by 0.5 m.
The three body angular-rate RMSE values are normalized by 0.2 rad/s and their
squared values are averaged. Depth and angular-rate squared errors receive
equal weight. RMSE values are pooled by their sample counts. Candidate
selection uses only this accuracy objective, with alphabetical tie-breaking.
It does not impose the archived exploratory timing constraints, and it does not
promote a profile. The optional baseline is selected by the operator for
reporting and does not affect the frozen winner.

The input summaries describe relative depth computed from pressure residuals
and body angular-rate residuals. They do not establish full attitude, position,
linear velocity, motor transient identification, or added mass. The archived
replay assumes zero initial linear velocity. Contact steps may confound an
interpretation as free-water error. The four regression trials have been
examined previously and are not an independent new test set.

## Reproduction

Use new output paths. These commands read the existing archive and require no
new replay or access to a vehicle. Replace the example output root with an
unused location. Run selection first and preserve its `freeze.json` before
opening the regression results for evaluation.

```bash
cd /home/khm/UUV-SIM/main
archive=/home/khm/UUV-SIM/stage2-ff51c74/calibration/run2
output=/home/khm/UUV-SIM/stage3-cpu-b9e6db6/real2sim-scoring
.venv/bin/python -m tools.score_real2sim freeze "$archive/training_selection.json" "$output/selection"
.venv/bin/python -m tools.score_real2sim evaluate "$output/selection/freeze.json" "$archive/results.json" "$output/evaluation" --baseline standard
```

The freeze contains training scores and a canonical hash of the training
section. `evaluation/windows.csv` gives candidate, trial, start time, horizon,
relative-depth and per-axis angular-rate errors, sample counts and contact
steps. `evaluation.json` contains pooled scores and provenance. The four SVG
plots show pooled relative-depth and roll, pitch and yaw rate RMSE by horizon.
Individual windows and pooled values have different aggregation levels.

The archive originally selected `previous_dfki_fit` using the same accuracy
objective. For this archived evaluation, pooled 10 s relative-depth RMSE is
0.34385 m for that profile and 0.55832 m for `standard`. These are reproduced
archive values, not a new validation experiment or evidence of full 6-DOF
accuracy. The separate exploratory cost-qualified selection in the original
shared-host run had no feasible candidate and is not recomputed here.
