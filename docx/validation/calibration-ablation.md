# Accuracy-only feature ablation

Thirty 10 s windows use the five exact training starts and saved standard/calibrated profiles from run2. No regression data select or adjust this ablation.
The runs overlapped CFD work. No compute costs were collected and no real-time cost claim is made.
Every candidate uses Newton SolverMuJoCo at the frozen 1 ms timestep, causal measured PWM/voltage and the same initial states.

| Candidate | Normalized objective | Depth RMSE 1/3/5/10 s (m) | Rate RMSE 10 s x/y/z (rad/s) | Contact steps |
| --- | ---: | --- | --- | ---: |
| standard_6dof | 0.415062 | 0.014558/0.041919/0.061955/0.261881 | 0.206888/0.292411/0.213279 | 0 |
| instant_motor | 0.425882 | 0.014914/0.042559/0.063011/0.263683 | 0.211399/0.289080/0.216351 | 0 |
| inflow_prior | 0.369322 | 0.014373/0.039089/0.057428/0.184610 | 0.199666/0.275809/0.190973 | 0 |
| translation_damping_only | 91.935840 | 0.017892/0.041154/0.071023/0.228813 | 8.015188/1.709597/3.593646 | 0 |
| sealed_displacement | 0.415062 | 0.014558/0.041919/0.061955/0.261881 | 0.206888/0.292411/0.213279 | 0 |
| previous_dfki_fit | 0.152145 | 0.014673/0.050040/0.084223/0.174977 | 0.140753/0.209627/0.153468 | 0 |

The reference already has six-axis damping. translation_damping_only removes only the angular damping terms, retaining translation damping.
instant_motor removes only rotor response lag by returning the measured-curve target RPM immediately. Existing steady thrust, deadband and voltage interpolation are retained; no time constants are invented.
inflow_prior enables the existing bounded inflow model with its uncalibrated defaults and explicit provenance.
sealed_displacement uses the existing eight electronics/battery/foam proxy geoms. The DFKI scene includes vehicle_body.xml, and all eight names were checked in the compiled model before replay. The open frame and motors are excluded.
Runtime logs confirm that the 0.00799219 m3 proxy was normalized to 0.01001200 m3. The sealed-geometry results equal the reference for these fully submerged windows; they do not validate partial immersion or surface crossing.
previous_dfki_fit is the existing earlier calibrated profile, not a newly identified coefficient set.
Added mass remains zero because no newly measured coefficient is available; this does not validate added-mass or Coriolis accuracy.

The objective uses the same fixed 0.5 m depth and 0.2 rad/s rate scales as run2, equally weighted across 1/3/5/10 s.
These five initial training windows, zero initial linear velocity, unmodeled tether and previously used recordings limit generalization. Independent external recordings and geometry-specific validation remain necessary.

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 .venv/bin/python tools/axis_ablation_accuracy.py /home/khm/UUV-SIM/stage2-ff51c74/calibration/run2 OUTPUT
```
