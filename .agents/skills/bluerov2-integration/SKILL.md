---
name: bluerov2-integration
description: Validate the BlueROV2 local ArduSub SITL, Viser station, Zenoh and optional ROS 2 sensor and control integration.
---

# Bluerov2 Integration

Read `context/project/architecture.md` and `docx/communication.md`. Confirm the local simulator profile, loopback ports, device, sensor streams and SITL prerequisites before launch. Use `make blue` for the optional CAD station and `make blue DEVICE=cuda GRAPH=1` for its GPU path. Use `make agent-integration` or the documented station qualification when the corresponding prerequisites are present. Inspect clock and sensor sequence gaps, input response and confirmed disarm. GUI changes also need a real running screenshot as stated in `AGENTS.md`.

Preserve sensor capture times and control cadence. If a port or dependency is unavailable, report the exact blocker and run independent checks. Do not equate an opened page or average 2,000 Hz with full control or deadline verification. Check logs for errors and stop only processes launched for the test. This skill covers local simulation, with no authorization to control physical hardware. Record the result with `make agent-report KIND=test` or `KIND=progress` and the corresponding template.
