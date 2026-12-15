---
name: project-development
description: Implement, debug, refactor or review a UUV-SIM feature or defect while preserving the established behavior and interfaces.
---

# Project Development

Inspect the relevant callers, configuration and tests first. Reproduce a defect and add a focused regression test where it can prove the fix. Implement a bounded change using existing dependencies, then run `make agent-check FILES='path ...'` and any relevant integration checks. Use `make agent-verify` when its scope fits the change. If test selection is uncertain, widen it and disclose any unavailable prerequisite. Read `context/standard/development.md` and `context/project/architecture.md` for project-specific contracts.

On failure, inspect the actual error, fix the cause and rerun. Review both the diff and unstaged work before reporting. Update user documentation and `context/project/status.md` when behavior or decisions change. For a requested specification, bug or review draft use `make agent-report KIND=feature`, `KIND=bug` or `KIND=review`, backed by `templates/`. Do not use for benchmark claims without the performance skill. A pass requires behavior and affected regression checks to be demonstrated. Profile changes must preserve the existing selectable profiles unless requested.
