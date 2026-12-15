---
name: project-git
description: Inspect, review, prepare or perform authorized UUV-SIM Git operations including branches, commits, conflicts and PR drafts.
---

# Project Git

Inspect `git status -sb`, `git diff`, `git diff --cached`, the current branch and remotes. Use `make agent-review` and the affected checks before preparing a commit. Separate user changes and stage only requested files. For a requested PR or commit draft use `make agent-report KIND=pr` or `KIND=commit` and the repository templates. Consult `context/standard/git.md` for branching and CI context. This skill does not authorize a commit, push, PR, tag, release, force operation or history rewrite.

For an authorized push, inspect the target, fetch and compare the remote branch, and verify the result after pushing. Handle conflicts by inspecting both versions, preserving intended behavior and retesting. On a failed check or divergent history, explain the failure and resolve it within the requested scope. Never include credentials, datasets or generated local state. Successful completion requires the intended diff and requested validation to be evidenced. See `.github/PULL_REQUEST_TEMPLATE.md`, `templates/commit.md` and `templates/review.md`.
