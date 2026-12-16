# Standard CAD numerical checks

See [raw summary, input hashes, per-world comparisons and reset controls](blue-standard-worlds.json). These are unpaced physics runs on the Ryzen 9 9950X3D and RTX 5080. No station, SITL or sensor output was enabled. The two experiments use different command interfaces.

## Single vehicle

Run `python -m tools.vehicle_trial run OUT --engine newton-mujoco --profile bluerov2_cad --device cpu --scenario decay --seconds 60` and repeat with CUDA and `--cuda-graph`. Compare with `python -m tools.vehicle_trial compare CPU CUDA REPORT.json docx/validation/ut27-data/numeric-gates.json`. Keep the original final ESC order and 14.8 V supply. The smooth [prespecified gates](ut27-data/numeric-gates.json) apply to the complete overlapping intervals. The 30 s recorded case uses the STEP 1 schedule. The installed clock correction stays off for unpaced replay.

| Scenario | Seconds | Position RMSE mm | Attitude RMSE rad | Contact steps CPU / CUDA | Contact flag differences | Smooth verdict |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| decay | 60 | 0.57081 | 0.0000910 | 0 / 0 | 0 | PASS |
| cycle | 10 | 0.05748 | 0.0000035 | 0 / 0 | 0 | PASS |
| entry | 5 | 0.18066 | 0.0000006 | 0 / 0 | 0 | Separate case |
| partial | 5 | 0.00193 | 0.0000007 | 0 / 0 | 0 | Separate case |
| floor | 5 | 0.19732 | 0.0000227 | 31 / 31 | 0 | Separate case |
| recorded | 30.0 | 2.99443 | 0.0009731 | 282 / 289 | 155 | Separate case |

## Independent batches

The serial reference uses native MuJoCo. The CUDA path uses Newton and MJWarp with five steps per graph. Both load matching CAD collision geometry and six motors. They warm two neutral ticks, then apply the same precomputed float32 actuator targets at 100 Hz with seeded current perturbations. CPU command generation and the one-time CUDA upload are excluded. The inclusive timers cover stepping through extraction of the final pose, twist, motor and input arrays. They exclude setup, CSV serialization and process startup. They include no per-step policy readback. GPU memory is Warp pool high water. RSS is process peak including startup.

| Worlds | CPU steps/s A / B | CUDA steps/s A / B | Peak position error mm | Peak attitude error rad | CPU / GPU process RSS MiB | Warp pool MiB |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | 24,427 / 24,159 | 3,834 / 3,835 | 0.005897 | 0.00000009 | 795 / 1080 | 46.8 |
| 8 | 23,693 / 24,062 | 30,412 / 30,393 | 0.009481 | 0.00000074 | 750 / 981 | 52.2 |
| 32 | 24,203 / 24,265 | 119,876 / 119,793 | 0.011185 | 0.00000096 | 769 / 981 | 70.9 |

CPU endpoints were byte identical. The CUDA repeats had 0, 1 and 2 nonidentical rows, respectively. The largest repeated component difference was 2.61e-7. No contact points were counted in the batches. All six motor endpoints met the component criteria. These are endpoint checks only. The aggregate rate cannot predict a single closed loop.

Run this shell recipe in a fresh directory under a checkout. Set `n` to 1, 8 or 32. Use reset and fresh only for 8 and 32. Keep the CFD default for earlier studies.

```bash
p=.venv/bin/python
n=8
args=(--profile bluerov2_cad --worlds "$n" --seed 731 --current-spread 0.025)
gpu() { "$p" -m tools.vehicle_worlds "${args[@]}" --graph-steps 5 "$@"; }
gpu --steps 2000 --output gpu
gpu --steps 2000 --output repeat
"$p" -m tools.vehicle_worlds_cpu "${args[@]}" --steps 2000 --output cpu --gpu-dir gpu
"$p" -m tools.blue_world_check gpu repeat
if (( n > 1 )); then
    gpu --steps 2000 --reset-world 1 --reset-step 1003 --output reset
    gpu --steps 997 --output fresh
    "$p" -m tools.blue_world_check gpu reset --fresh fresh
fi
```

World 1 was reset after 1,003 of 2,000 ticks. Compare its endpoint to the fresh 997-step run and every other endpoint to the full control. Pose and twist components met the existing 1e-6 check, motor RPM met 1e-4 and thrust met 0.002 N. Inputs and counters matched. Bitwise repeatability failed in some worlds. Reset of world zero, contact resets and shared-fluid interaction remain outside the supported cases.
