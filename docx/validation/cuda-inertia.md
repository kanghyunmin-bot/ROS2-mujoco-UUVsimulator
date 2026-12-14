# CUDA diagonal added-mass experiment

The optional single-world CUDA path implements the CPU diagonal added-mass
and corresponding Coriolis wrench in body axes about the center of mass.
The coefficients come from the selected profile. The production Standard6
profiles retain zero added mass. No measured BlueROV2 added-mass coefficients
are claimed here.

This is an explicit force with one-sample delayed relative acceleration. The
implementation uses the same body-relative velocity difference as the CPU
model, applies the submerged fraction once and retains the ordinary rigid
solver inertia. A fresh sample, hold release or paused tick reseeds the
history so that resumption does not add an artificial acceleration impulse.
An external clock rewind or change in the expected tick interval is rejected because the live CUDA
solver clock cannot currently be resynchronized safely. Full added-mass
matrices, spatial current fields, multi-world added mass and the other
unsupported hydrodynamic modes remain rejected.

An admission guard compares diagonal added mass against a conservative lower
bound based on the root body's mass and smallest principal inertia. It rejects
negative, non-finite and excessive values. Passing this guard is necessary
for the simple free-motion feedback recurrence and does not prove stability
in contact or during arbitrary maneuvers. The default zero-mass execution
does not launch the added-mass kernel or copy its time interval.
For added mass, the live driver uploads an interval before every step. A
direct uncaptured hull launch requires a new interval for each invocation.
CUDA Graph replay bypasses Python launch validation, so any future caller of
the captured kernel must still update the persistent interval before replay.

Focused synthetic verification is run with:

```bash
.venv/bin/python -m pytest tests/test_cuda_inertia_live.py \
  tests/test_warp_added_mass_probe.py tests/test_warp_vehicle_hull.py -q
```

The tests compare component wrenches against the CPU model, check pause and
release history, exercise normal and CUDA Graph integration, and perform a
short finite contact check. They do not establish long-duration stability,
full CPU/GPU contact trajectory agreement, real-time timing, or physical
accuracy. The numerical coefficients used by the tests are synthetic. Full
qualification requires independently identified coefficients and matched
longer contact and closed-loop trials.
