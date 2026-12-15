"""Local, worktree-specific evidence and drafts. No staged or tracked writes."""
from __future__ import annotations

import hashlib
import json
import os
from datetime import datetime, timezone
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
LOCAL = ROOT / ".agent-local"
PYTHON = ROOT / ".venv/bin/python"
TEMPLATES = {k: Path("templates", k + ".md") for k in
             "commit feature review decision test benchmark experiment release progress handoff".split()}
TEMPLATES["pr"] = Path(".github/PULL_REQUEST_TEMPLATE.md")
for key in ("issue", "bug"):
    TEMPLATES[key] = Path(".github/ISSUE_TEMPLATE", key + ".md")


def now():
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def read(path, default=None):
    try:
        return json.loads(path.read_text())
    except (FileNotFoundError, json.JSONDecodeError):
        return default


def save(path, data):
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    text = data if isinstance(data, str) else json.dumps(data, indent=2, ensure_ascii=True) + "\n"
    with tempfile.NamedTemporaryFile("w", dir=path.parent, delete=False) as f:
        f.write(text)
    os.replace(f.name, path)


def git(*args, check=True):
    p = subprocess.run(["git", *args], cwd=ROOT, capture_output=True, timeout=30)
    if check and p.returncode:
        raise RuntimeError("Git " + args[0] + " failed. Check the index, revision and repository access.")
    return p.stdout.decode(errors="surrogateescape").rstrip("\n") if not p.returncode else ""


def head():
    return git("rev-parse", "--verify", "HEAD", check=False)


def names(*args):
    return [p for p in git(*args, "-z").split("\0") if p]


def changed(base=None, staged=False):
    if staged:
        return names("diff", "--cached", "--name-only", "--no-renames")
    base = base or head()
    return sorted(set(names("diff", "--name-only", "--no-renames", *([base] if base else []))
                      + names("ls-files", "--others", "--exclude-standard")
                      + ([] if base else changed(staged=True))))


def snapshot():
    """Fingerprint HEAD, index and dirty file bytes, including untracked changes."""
    revision = head()
    branch = git("branch", "--show-current") or "(detached)"
    paths = changed()
    index = git("ls-files", "--stage", "-z")
    digest = hashlib.sha256(os.fsencode(index))
    for name in paths:
        f = ROOT / name
        digest.update(os.fsencode(name) + b"\0")
        try:
            if f.is_symlink():
                digest.update(os.fsencode(os.readlink(f)))
            elif f.is_file():
                with f.open("rb") as src:
                    digest.update(hashlib.file_digest(src, "sha256").digest())
                digest.update(str(f.stat().st_mode).encode())
            else:
                digest.update(b"missing")
        except FileNotFoundError:
            digest.update(b"changed")
    return {"head": revision, "branch": branch, "fingerprint": digest.hexdigest(),
            "changes": paths, "staged": changed(staged=True),
            "last_commit_files": names("diff-tree", "--root", "-m", "--no-commit-id", "--name-only",
                                       "--no-renames", "-r", revision) if revision else []}


def same(a, b):
    return all(a.get(k) == b.get(k) for k in ("branch", "head", "fingerprint"))


def evidence(current):
    last = read(LOCAL / "latest.json", {})
    if not last:
        return "No local validation recorded."
    ok = same(last.get("revision", {}), current)
    tree = last.get("index_tree")
    if last.get("outgoing"):
        ok = not current["changes"] and current["head"] in {r["head"] for r in last["outgoing"]}
    if tree and current["head"]:
        ok = not current["changes"] and tree == git("rev-parse", "HEAD^{tree}")
    scope = "matching snapshot" if ok else "stale or different snapshot"
    return f"{last['action']} {last['status']} at {last['time']} ({scope}). See .agent-local/latest.json."


def draft(kind, current, modules, paths):
    if kind not in TEMPLATES:
        raise ValueError("Unknown KIND. Choose " + ", ".join(TEMPLATES))
    template = (ROOT / TEMPLATES[kind]).read_text()
    template = re.sub(r"^---\n.*?\n---\n", "", template, flags=re.S)
    names_text = ", ".join(modules) or "project"
    subject = "Update " + names_text.split(", ")[0] + " for BlueROV2"
    if "automation" in modules:
        subject = "Automate repository checks and BlueROV2 validation"
    tech = (ROOT / "context/project/status.md").read_text()
    overview = tech.partition("## Goal and current state")[2].split("## ")[0].strip()
    priorities = tech.partition("## Priorities and outstanding evidence")[2].strip().split("\n\n")[0]
    validation = evidence(current)
    scope = f"Review {len(paths)} paths in {names_text}."
    for k, v in {"subject": subject, "validation": validation, "scope": scope,
                 "summary": overview or "See context/project/status.md.",
                 "priorities": priorities or "Review context/project/status.md."}.items():
        template = template.replace("{" + k + "}", v)
    if kind == "commit":
        dest = LOCAL / "reports/commit.md"
        save(dest, template)
        return dest
    lines = [template.rstrip(), "", "## Local evidence", "",
             f"Branch `{current['branch']}` at `{current['head'][:12] or 'unborn'}`.",
             f"{len(current['changes'])} changed paths. {len(current['staged'])} staged paths.",
             scope, ""]
    if kind not in ("handoff", "progress"):
        lines.append(validation)
    for path in sorted((LOCAL / "results").glob("*.json")):
        result = read(path, {})
        if not same(result.get("revision", {}), current):
            continue
        counters = ", ".join(c["summary"] for c in result["commands"] if c.get("summary"))
        lines.append(f"- `{result['action']}` {result['status']} {counters}".rstrip())
        lines.extend(f"  - Skipped {reason}" for reason in result.get("skipped", []))
    lines.extend(["", "### Affected paths", ""])
    if paths:
        lines.extend(f"- `{p!s}`" for p in paths[:30])
        if len(paths) > 30:
            lines.append(f"- {len(paths) - 30} additional paths in the change set.")
    if kind in ("experiment", "benchmark"):
        metrics = read(LOCAL / "benchmarks/latest.json", {})
        lines.append("Benchmark record " + (str(metrics.get("status", "see local metrics")) if metrics
                                           else "unavailable") + ". See .agent-local/benchmarks/.")
        if metrics:
            lines.append(f"Measurement mode `{metrics.get('mode')}` on {metrics.get('device')}, "
                         f"scenario `{metrics.get('scenario')}`, {metrics.get('repeats')} repetitions.")
            if metrics.get("mode") == "benchmark" and "p99_median_ms" in metrics:
                lines.append(f"Median P99 {metrics['p99_median_ms']:.4f} ms. "
                             f"Numerical gate {metrics.get('accuracy', 'unverified')}.")
    if kind in ("progress", "handoff"):
        lines.extend(["", "## Resume", "", "Run `make agent-status` and compare `context/project/status.md` with the tree.",
                      "Review the affected modules before using `make agent-verify`."])
    dest = LOCAL / ("handoff.md" if kind == "handoff" else f"reports/{kind}.md")
    save(dest, "\n".join(lines) + "\n")
    return dest


def sync(event, paths=None):
    from impact import plan

    current = snapshot()
    paths = paths if paths is not None else current["changes"] or current["last_commit_files"]
    scope = plan(paths, quick=False)
    shared = ROOT / "context/project/status.md"
    summary = shared.read_text() if shared.exists() else ""
    current.update(time=now(), event=event, event_paths=paths, modules=scope["modules"],
                   context=scope["context"], validation=evidence(current),
                   shared_summary="context/project/status.md",
                   summary_sha256=hashlib.sha256(summary.encode()).hexdigest(),
                   resume="make agent-status")
    save(LOCAL / "state.json", current)
    draft("handoff", current, current["modules"], paths)
    return current
