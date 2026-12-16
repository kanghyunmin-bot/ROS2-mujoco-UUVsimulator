# UUV-SIM developer guide

Trace thruster commands, sensor measurements and depth conversions on the BlueROV2 Standard. You can inspect the registered Python modules and C++ headers without starting the simulator.

| Task | Start here |
| --- | --- |
| Install and reproduce the Standard station and application checks | [Standard release notes](validation/blue-standard-release.md) |
| Run without ROS 2, connect optional components or check clocks, batteries and commands | [Communication and validation](communication.md) |
| Generate a vehicle from geometry and ROS 2 recordings, fit it and compare errors | [Vehicle calibration](vehicle-lab.md) |
| Check thrust by voltage and PWM or deceleration on reversal | [T200 and sensor API](api/python.md) |
| Check axis conventions and depth units | [Architecture and coordinate frames](architecture.md) |
| Migrate functions, settings or retired features | [Migration guide](migration.md) |
| Check the latest depth errors, station timing and implementation status | [UT27 follow-up](validation/ut27-follow-up.md) |
| Review CPU and CUDA timing, recorded data, batch scaling and scope | [UT27 results](validation/ut27-gpu.md) |
| Reproduce earlier experiments and plots | [Reproducing earlier versions](legacy.md) |

## Build locally

From the repository root on Ubuntu 24.04 with Python 3.12, run the commands below. The documentation builds without ROS 2, MuJoCo or a GPU.

```bash
sudo apt-get install python3.12-venv doxygen graphviz
make docs-setup
make docs-check
make docs-serve
```

Open the [local site](http://127.0.0.1:8000/) and stop the preview with Ctrl+C. `make docs` writes the static site to `.docs-build/site/`. Keep build output and virtual environments out of Git.

## Download the site from GitHub

Find the commit in [Developer docs runs](https://github.com/kanghyunmin-bot/ROS2-mujoco-UUVsimulator/actions?query=workflow%3A%22Developer+docs%22) and download `uuv-docs-<SHA>`.
Extract the archive and run `python3 -m http.server 8000 --bind 127.0.0.1` from the extracted folder to enable search and internal links. Check `revision.txt` for the code revision.

## Writing guidelines

- Use English throughout the project, including interface labels, screenshots, diagnostics, code comments and documentation.
- Define API contracts in Python docstrings and C++ Doxygen comments. Include units, axis conventions, return values and error conditions.
- Distinguish hardware measurements, CFD estimates and calibrated values. Record each source and its scope.
- Record design rationale in [Architecture](architecture.md) and actions for existing users in the [migration guide](migration.md).
- Edit the source of generated HTML and API listings. Regenerate the output with the build tools.
