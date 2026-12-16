# Standard CAD calibration review

All candidates stayed offline. The onboard workflow read nine derived four-topic DFKI bags. Before fitting, 9 SQLite files and 63 source CSV digests matched the reviewed recordings. The four onboard topics cover the battery, PWM, attitude and pressure. The motion audit uses additional Qualisys records. No measured RPM, horizontal truth from the bags or independent holdout is available.

## Geometry and passive behavior

Generate the independent scene with `python -m tools.blue_collision OUTPUT --shrouds`. The open frame uses 12 proxies and 24 shroud pieces. Sealed displacement is evaluated separately. The six actuator positions and directions match in the replay and station scenes. The installed CAD profile uses a mass of 10.01194 kg, principal inertias of 0.099, 0.178 and 0.269 kg m² and zero diagonal added mass. The sealed shape volume of 0.00884 m³ describes the immersion model. Actual loaded displacement, inertia, tether forces, trim and effective added mass remain uncertain.

Run `python -m tools.blue_passive` for one-second neutral Newton CPU trajectories, sampled every 10 ms. The half-step experiment changes the in-memory timestep before solver creation. It leaves the station unchanged. The position RMSE at 0.5 versus 0.25 ms was under 0.001 mm at rest, 0.046 mm in free decay, 0.165 mm at water entry and 0.879 mm at floor contact. During free decay rigid-body kinetic energy fell from 0.872 to 0.102 J. The contact case recorded 31 contact steps at 0.5 ms. Separate tests cover positive and negative drag, submerged trim, restoring torque, clipped displacement, inertia, synthetic added mass and CUDA floor recovery.

## Training and regression

Follow [the onboard commands](../vehicle-lab.md#bluerov2-onboard-preset) and [30 s preparation](bluerov2-cad.md#thirty-second-replay-with-a-frozen-fit). Use the fresh CPU fit for yaw selection. CPU training evaluated 29 profiles. The 27-world CUDA screen took 39.207 s for 4,050,000 steps, about 103,297 vehicle steps/s excluding setup and CPU verification. Both chose `z0.25_b-0.005_v1.1`. The two motion tables, depth residual tables and depth plots matched byte for byte. Replaying 7m reproduced the saved pressure, rates and attitude files for all three windows on each path.

A separate 27-candidate CAD search with five training trials froze `joint-b+0.0050` before scoring 7m, 12m, 14m and serpentine. Replay uses 1 ms integration, one second of prior history, observed ESC commands and voltage. Compute the following values with `python -m tools.blue_residuals HORIZON`. The tool checks timestamps, the locked training choice and pooled values. Angular differences are wrapped, depth uses the change from the first pressure residual, 1000 kg/m³ and 9.80665 m/s². Bias means simulation minus measurement. Compare the fitted baseline with the candidate. Neither is the live station profile.

![Four paired residuals](blue-standard-calibration.png)

| Axis | Baseline RMSE | Candidate RMSE | Baseline bias | Candidate bias | Baseline absolute P95 | Candidate absolute P95 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| roll_rad | 0.11770 | 0.11709 | -0.02068 | -0.01984 | 0.26495 | 0.26347 |
| pitch_rad | 0.21909 | 0.21891 | -0.04996 | -0.04981 | 0.51372 | 0.51307 |
| yaw_rad | 0.78102 | 0.71134 | 0.23717 | 0.23553 | 1.56449 | 1.44829 |
| roll_rate_rad_s | 0.12538 | 0.12543 | -0.00132 | -0.00139 | 0.25550 | 0.25521 |
| pitch_rate_rad_s | 0.21661 | 0.21648 | 0.00405 | 0.00384 | 0.49400 | 0.49346 |
| yaw_rate_rad_s | 0.16897 | 0.17115 | 0.01576 | 0.01456 | 0.30465 | 0.29433 |
| relative_depth_m | 0.41100 | 0.37322 | 0.08143 | -0.03978 | 0.74603 | 0.82390 |

Yaw-rate and roll-rate RMSE increased. Depth absolute P95 also increased. Smaller pooled errors do not imply smaller errors for every maneuver.

| Trial | Baseline RMSE | Candidate RMSE | Baseline bias | Candidate bias | Baseline absolute P95 | Candidate absolute P95 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 7m yaw_rad | 0.81022 | 0.69237 | -0.67585 | -0.58163 | 1.27348 | 1.08701 |
| 7m relative_depth_m | 0.53978 | 0.62821 | -0.44675 | -0.55603 | 0.81260 | 0.89730 |
| 12m yaw_rad | 0.94528 | 0.89338 | 0.70323 | 0.67556 | 1.62136 | 1.49529 |
| 12m relative_depth_m | 0.36306 | 0.22760 | 0.27508 | 0.15241 | 0.61195 | 0.40044 |
| 14m yaw_rad | 0.87331 | 0.78545 | 0.70352 | 0.63337 | 1.77885 | 1.59342 |
| 14m relative_depth_m | 0.25891 | 0.13334 | 0.22730 | 0.10318 | 0.36850 | 0.22603 |
| serpentine yaw_rad | 0.35675 | 0.35999 | 0.21776 | 0.21483 | 0.56962 | 0.56965 |
| serpentine relative_depth_m | 0.43065 | 0.30487 | 0.27008 | 0.14131 | 0.74603 | 0.54411 |

[Per-run results and hashes](blue-standard-calibration.json) include all seven axes, contact counts, topic coverage, motor geometry, valid reference masks summarized by counts and gaps, and the two training pipelines. The separate [motion audit](bluerov2-cad.md#matched-replay-and-motion-reference) reproduced previous scores to 1e-10. The circle record lacks initial alignment. The offset from the Qualisys origin to the vehicle origin remains unknown. Candidate promotion remains blocked pending independent data, acceptance criteria and authorization.
