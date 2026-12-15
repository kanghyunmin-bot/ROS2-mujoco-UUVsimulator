---
name: bluerov2-calibration
description: Run or assess UUV-SIM BlueROV2 recorded-log replay and offline calibration including motor initialization and yaw residuals.
---

# Bluerov2 Calibration

Verify input bag identity and coverage before selecting an experiment. Read `context/project/validation.md` and `docx/validation/bluerov2-cad.md`. `tools.blue_initial_fit` reuses frozen heave and yaw inputs, selects a causal PWM and voltage initialization using training windows, then evaluates previously studied recordings. For a 30 s comparison use `tools.blue_horizon_fit` with the matching heave and yaw directories. Run the commands in the validation document using new output folders. Record freeze hashes and keep training selection separate from evaluation. The old evaluation recordings are regression data.

Compute yaw, yaw-rate and relative-depth errors only where measurements exist, preserving timestamps and signed residuals. Compare paired windows and report both improvements and regressions, contact counts and missing history. Do not report horizontal trajectories or measured rotor speed unless supplied by the data. Keep candidates offline unless promotion is explicitly supported by evidence and authorization. If inputs or logs are missing, report which prerequisite prevents the comparison. Use `make agent-report KIND=experiment` or `KIND=benchmark` and the matching templates for a requested draft.
