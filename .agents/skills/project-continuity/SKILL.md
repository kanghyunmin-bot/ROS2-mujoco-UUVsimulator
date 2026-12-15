---
name: project-continuity
description: Resume UUV-SIM work or summarize progress by reconciling project status, Git and validation evidence; use for continuation or handoff requests.
---

# Project Continuity

Read `context/project/status.md`, then run `make agent-status` and inspect `git status -sb` and recent history. Check whether local `.agent-local/state.json`, `.agent-local/handoff.md` and `.agent-local/latest.json` still correspond to the current commit and tree. Treat stale or absent evidence as a reason to inspect the code and records, not as proof of a result. For implementation, select a more specific repository skill and use `make agent-install` if the local automation needs activation. Do not use this skill for unrelated repositories.

Update the shared status only when decisions, priorities or verified outcomes change. Use `make agent-handoff` to refresh local handoff evidence and `make agent-report KIND=progress` or `KIND=handoff` for requested drafts. Report actual changes, failures, prerequisites and pending work. If local state cannot be refreshed, preserve it and report the cause. See `templates/progress.md`, `templates/handoff.md` and `context/standard/development.md`.
