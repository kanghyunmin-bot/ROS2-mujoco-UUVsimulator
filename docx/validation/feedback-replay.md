# Common underwater feedback replay

This experiment prepares a reduced BlueROV2 Standard six-actuator rigid body
with the same mass, center of mass and base principal inertia in all engines.
Six tiny visual rotor bodies contribute to the mass and their separate rotor
inertias are omitted equally. Each engine starts from the same COM position,
identity orientation and zero twist. It evaluates the same submerged model
from its own body velocity and angular velocity before each 0.5 ms step.

The common equations use world-frame current `(0.2, -0.1, 0.05) m/s` and
body-frame diagonal linear and quadratic damping from `bluerov2_cfd`, including
rotation. Resistance opposes signed water-relative body twist. A world-vertical
buoyant force at the configured CoB supplies its COM torque, and weight is
added once as an external force. Native gravity, native hydrodynamics and
contacts are disabled. The experimental CFD profile does not establish
physical accuracy, and its translational coefficients are symmetric here.
Added mass, shaft reaction, wave effects, inflow and free-surface crossings
are excluded.

Six distinct bounded synthetic PWM waveforms are evaluated through the
production standalone T200 model at each step at a fixed 14.8 V. The resulting
body-frame force and COM moment use the MJCF actuator site axes and lever
arms. Input PWM, RPM and individual thrust are saved in `motors.csv`. The
motor response constants remain uncalibrated priors. The precomputed motor
trace depends only on PWM and voltage because inflow is disabled. The
hydrodynamic load is recomputed from each engine's current state, so the
simulation is a coupled free-water response rather than a frozen net-wrench
replay. This reduced model is not the complete production vehicle runtime.

Use a fresh destination and run sequentially after timing experiments. The
existing Stonefish toolchain, Gazebo image and Isaac Sim installation are
required. `score.py` reports numeric differences from the native MuJoCo proxy.

```bash
cd /home/khm/UUV-SIM/main
out=/home/khm/UUV-SIM/stage5-comparison/feedback-1
for action in prepare stonefish gazebo isaac score; do
  bash tools/wrench_replay/feedback.sh "$action" "$out"
done
```

Each output contains 2,000 post-step samples covering one second. The manifest
hashes the common inputs and native trace. The six motor schedules and body
force/moment table are shared by all engines. Raw pose and COM-twist traces
are retained individually. Any engine error invalidates that comparison.
No tolerances have been relaxed to obtain agreement. Numerical comparison
against a shared implementation is not a measured real-world accuracy,
platform-native underwater physics, renderer or closed-loop controller test.

## Offscreen control

An optional offscreen run uses the same CPU PhysX body. A camera observes a
lit cube at 640 × 480 once per 100 steps. Each capture checks the physics
counter, time, pose and velocity before and after requesting an image.
The caller must also compare the final output trace to the run with no RGB
captures. Both variants start a headless application. Only one enables the
camera and RGB readback. The proxy excludes the BlueROV2 meshes, water
appearance, underwater camera effects and the Viser client.

The implementation follows the [Replicator zero-time capture example](https://docs.isaacsim.omniverse.nvidia.com/6.0.1/replicator_tutorials/tutorial_replicator_getting_started.html).
Run with the installed Isaac Sim Python environment and new output paths.

```bash
py=$HOME/robotics/IsaacLab/env_isaaclab/bin/python
"$py" tools/wrench_replay/feedback_isaac.py "$out/loads.txt" "$out/isaac-render.txt" --render-dir "$out/rgb"
cmp "$out/isaac.txt" "$out/isaac-render.txt"
```
