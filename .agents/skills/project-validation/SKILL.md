---
name: project-validation
description: Choose and run UUV-SIM unit, regression, integration, build and documentation checks for changed files.
---

# Project Validation

Inspect the requested scope and changed paths. Run `make agent-check FILES='path ...'`, then `make agent-test`, `make agent-integration`, `make agent-build` or `make agent-docs` as required by the affected behavior. `make test` exercises the standard suite and `make test-jazzy` adds the ROS 2 Jazzy environment. `make docs-check BASE=<base>` checks the documentation and public API. The existing CI workflows also perform standalone and documentation checks. Consult `context/project/validation.md` and `context/standard/development.md`.

A passing check must actually run and exit successfully. Report skips, unavailable CUDA, ROS, SITL and recorded data, and keep failed output. Diagnose and rerun failed affected checks. For an evidence draft use `make agent-report KIND=test` and `templates/test.md`. A docs-only change does not automatically require a GPU or long benchmark. This skill does not publish results or start hardware.
