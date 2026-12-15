# Development standards

Reuse existing modules and dependencies. Python uses the pinned `.venv` environment in `requirements.txt`, with Python 3.12 tested for ROS 2 Jazzy. Do not change the shared environment or add dependencies without a reason. Keep configuration separate from source and preserve existing entry points and profiles. Validate inputs and surface errors instead of silently changing simulation behavior. Keep logs useful without exposing credentials or raw logs.

Inspect the relevant call path before editing, reproduce failures where practical and test behavior at its boundary. Use `make agent-check FILES='path ...'` for change-based selection. Broaden to `make test`, `make test-jazzy`, integration or benchmarks when affected. Run `make docs-check` for publishing, and include reproducible commands and evidence in technical documents. Respect repository English-language guidance and `tests/test_project_language.py`.

Report what was actually run and any missing hardware, data, ROS or GPU prerequisites. A successful average rate does not establish per-step deadlines. For architecture changes update `context/project/architecture.md` and the applicable user-facing documentation. For decisions, use `make agent-report KIND=decision`; for tests and experiments use `KIND=test`, `KIND=benchmark`, or `KIND=experiment`.

When updating a subsystem, use the recommended contexts emitted by `make agent-check` and confirm they still match public commands, interfaces, physics assumptions and measured evidence. A clean syntax check alone cannot confirm those decisions. Change the shared status only for durable findings. Machine-written reports stay local.
