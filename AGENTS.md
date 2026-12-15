# Project language

Use English for all new and updated project content. This includes GUI text, accessible labels, terminal output, screenshots, plots, README files, documentation, comments, docstrings, Doxygen entries, tests, commit messages and pull requests.

Keep API identifiers, protocol keys, commands, units and original measurement data intact. When changing controls, update their names in the guides and capture new screenshots from a running simulator.

Run `make test` and `make docs-check` before publishing. The language test flags Hangul in tracked text and paths. Review screenshots and other languages manually.

# Development workflow

Start by checking `git status -sb` and the latest commits. Run `make agent-status` for the local state and compare it with the tree. Read `context/project/status.md` for the current project summary, then open only the domain context and skills needed for the request. Check the actual implementation when the record is stale. During active development, run `make agent-install` to restore the repository automation if the hooks or watcher are missing, unless the user explicitly disabled automation (`.agent-local/disabled`) or paused the watcher (`.agent-local/watch.paused`). `make agent-status` only reports status.

Use the existing Make targets and `.venv`. Before changes, identify callers, dependencies and affected tests. For a bug, reproduce it and add an appropriate regression test. For performance work, capture a baseline and compare identical scenarios without concurrent heavy jobs. Use `make agent-check FILES='path ...'` for affected checks, then widen the scope when the impact is uncertain. Use `make agent-verify` for the relevant integrated checks and `make docs-check` when documentation or public interfaces change. Honor test failures and report unavailable GPU, ROS, SITL or external data separately.

Use [the command guide](context/project/automation.md) for event scope, dry runs and recovery. Keep `context/project/status.md` current when technical decisions, validation, or priorities change. Record local execution evidence with `make agent-handoff` and use `make agent-report KIND=...` when a report or draft is requested. Review the complete diff and user changes before committing. Preserve existing profiles and data, and never commit, push, open a PR, or command physical hardware without applicable user authorization. Use the matching template under `templates/` or `.github/` when preparing requested artifacts. Keep raw datasets, credentials and machine-local logs out of Git.

The repository skills under `.agents/skills/` describe focused workflows for development, Git, testing, BlueROV2 physics, calibration, performance, integration and project continuity. Select a relevant skill from its description for ordinary natural-language requests. Consult `context/standard/development.md`, `context/standard/git.md`, `context/project/architecture.md`, or `context/project/validation.md` only when relevant.
