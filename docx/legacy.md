# Reproducing earlier versions

## Baseline before documentation automation

[Commit 24708fee09](https://github.com/kanghyunmin-bot/ROS2-mujoco-UUVsimulator/tree/24708fee09e3d81d7f99d5eb29ba68616d51879e) preserves the original paths. Before citing a historical result or figure, verify the exact commit and experimental settings that produced it.

| Resource | Source and purpose |
| --- | --- |
| BlueROV2 Standard | [Vehicle geometry, T200 layout and motor directions](https://github.com/kanghyunmin-bot/ROS2-mujoco-UUVsimulator/blob/24708fee09e3d81d7f99d5eb29ba68616d51879e/docs/contracts/BLUEROV2_MODEL.md) |
| Real2Sim | [DFKI inputs and replay procedure](https://github.com/kanghyunmin-bot/ROS2-mujoco-UUVsimulator/blob/24708fee09e3d81d7f99d5eb29ba68616d51879e/docs/contracts/REAL2SIM_QUICKSTART.md) |
| Experiment records | [Original analysis scripts and report locations](https://github.com/kanghyunmin-bot/ROS2-mujoco-UUVsimulator/blob/24708fee09e3d81d7f99d5eb29ba68616d51879e/document/README.md) |

## Record an experiment for publication

Save the commit SHA, dataset version and time windows, vehicle configuration, voltage and PWM inputs, random seed, time step, command line and metric definitions. Keep calibration runs separate from evaluation runs. Archive the raw data and runtime environment separately because documentation snapshots omit them.

## Preserve a documentation version

GitHub Actions artifacts expire. For long-term storage, save a snapshot on a separate local branch from a clean working tree.

```bash
make docs-snapshot VERSION=v1.0.0
.venv-docs/bin/mike list --branch docs-versions
.venv-docs/bin/mike serve --branch docs-versions
```

Replace the example version with the actual release tag. The snapshot target refuses to overwrite an existing version and leaves publication to the maintainer.
