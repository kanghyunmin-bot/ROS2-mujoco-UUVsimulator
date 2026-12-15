#!/usr/bin/env python3
"""Repository-local commands and Git events for UUV-SIM."""
from __future__ import annotations

import contextlib
import fcntl
import json
import os
from pathlib import Path
import re
import shlex
import signal
import subprocess
import sys
import tempfile
import time

import git_hooks
from impact import inspect_files, plan
from validation import Checks, clean_env, metadata
import watcher
from workspace import (LOCAL, PYTHON, ROOT, changed, draft, evidence, git, head,
                       names, now, read, same, save, snapshot, sync)


def status():
    current = snapshot()
    old = read(LOCAL / "state.json", {})
    state = "missing" if not old else "current" if same(old, current) else "STALE"
    watch = watcher.control("status")
    hooks = git_hooks.status()
    print(git("status", "-sb"))
    print(git("log", "-3", "--oneline", check=False))
    print(f"State {state} | hooks {hooks['installed']} | watcher {watch['active']} | "
          f"checks {watch.get('checks', 0)}")
    print("Hooks", hooks["effective_hooks"])
    print(evidence(current))
    print("Review context/project/status.md • make agent-handoff refreshes local state.")
    if (LOCAL / "disabled").exists():
        print("Explicitly disabled. Use make agent-install to reactivate.")


def paths_from_request():
    raw = os.getenv("FILES")
    base = os.getenv("BASE")
    if base:
        base = git("rev-parse", "--verify", "--end-of-options", base + "^{commit}")
    if not raw:
        return changed(base), base or "HEAD"
    files = shlex.split(raw)
    if not files or any(Path(p).is_absolute() or ".." in Path(p).parts for p in files):
        raise ValueError("FILES must be repository-relative paths")
    paths = []
    for item in files:
        p = Path(item)
        if p.is_dir():
            paths.extend(git("ls-files", "-z", "--cached", "--others", "--exclude-standard", "--", str(p)).strip("\0").split("\0"))
        else:
            paths.append(str(p))
    return sorted(set(filter(None, paths))), base or "HEAD"


def review(paths, base="HEAD"):
    for args in [("diff", "--check"), ("diff", "--cached", "--check")]:
        git(*args)
    if base and head():
        print(git("diff", "--stat", base, "--"))
    print(git("status", "-sb"))
    print("Impact", json.dumps(plan(paths, quick=False)))
    errors = inspect_files(ROOT, paths)
    if errors:
        raise ValueError("\n".join(errors[:30]))


def precommit(checks):
    # Never stash, reset or add paths. Export the index including partial staging.
    paths = changed(staged=True)
    if not paths:
        print("No staged paths")
        return
    checks.record["index_tree"] = git("write-tree")
    with tempfile.TemporaryDirectory(prefix="uuv-index-") as folder:
        root = Path(folder)
        # Trial manifests read HEAD and Git status. Use a private index and
        # object alternates, never the developer's worktree or unstaged files.
        checks.run("git", "clone", "-q", "--shared", "--no-checkout", ROOT, root)
        checks.run("git", "read-tree", checks.record["index_tree"], root=root)
        git("checkout-index", "--all", "--prefix=" + folder + "/")
        checks.selected(paths, root=root, quick=True)
    git("diff", "--cached", "--check")


def prepush(checks):
    # Validate the exact outgoing commits. A dirty checkout or a different ref
    # must not supply code or test data in place of the object Git is sending.
    updates = set()
    for line in sys.stdin:
        local_ref, new, remote_ref, old = line.split()
        if not re.fullmatch(r"[0-9a-f]{40}|[0-9a-f]{64}", new) or not re.fullmatch(r"[0-9a-f]{40}|[0-9a-f]{64}", old):
            raise ValueError("Invalid pre-push object ID")
        if not new.strip("0"):
            continue
        target = git("rev-parse", "--verify", new + "^{commit}")
        base = git("rev-parse", "--verify", old + "^{commit}", check=False) if old.strip("0") else ""
        if not base:
            # New branches compare against an available local tracking baseline.
            for ref in ("refs/remotes/origin/main", "refs/heads/main"):
                candidate = git("merge-base", ref, target, check=False)
                if candidate and candidate != target:
                    base = candidate
                    break
        updates.add((target, base))
    for target, base in sorted(updates):
        with tempfile.TemporaryDirectory(prefix="uuv-outgoing-") as folder:
            root = Path(folder) / "checkout"
            checks.run("git", "clone", "-q", "--shared", "--no-checkout", ROOT, root)
            checks.run("git", "-c", "core.hooksPath=/dev/null", "checkout", "-q", "--detach", target,
                       root=root, env={"GIT_LFS_SKIP_SMUDGE": "1"})
            if base:
                paths = names("diff", "--no-renames", "--name-only", base, target)
                git("diff", "--check", base, target)
            else:
                # A new branch has no remote tree. Test its complete revision.
                paths = names("ls-tree", "-r", "--name-only", target)
                checks.skip("New or unknown remote base. No earlier API comparison available.")
            checks.record.setdefault("outgoing", []).append(dict(head=target, base=base, paths=paths))
            checks.selected(paths, root=root, base=base or target, publish=True)


def hook(event, args):
    if event == "commit-msg":
        lines = Path(args[0]).read_text(errors="replace").splitlines()
        subject = next((s for s in lines if s.strip() and not s.startswith("#")), "")
        if not subject or len(subject) > 72 or subject.endswith("."):
            print("Advice: use a short imperative subject. See templates/commit.md.", file=sys.stderr)
        save(LOCAL / "commit-msg.json", {"time": now(), "subject_length": len(subject)})
        return
    if event == "post-checkout" and args[-1:] == ["0"]:
        return
    if event == "post-commit":
        paths = snapshot()["last_commit_files"]
    else:
        before = args[0] if event == "post-checkout" else "ORIG_HEAD"
        prior = git("rev-parse", "--verify", before + "^{commit}", check=False)
        if prior and git("cat-file", "-t", prior, check=False) == "commit":
            paths = names("diff", "--no-renames", "--name-only", prior, "HEAD")
        else:
            paths = snapshot()["last_commit_files"]
    info = sync(event, paths)
    if event in ("post-checkout", "post-merge"):
        deps = [p for p in paths if p.startswith("requirements") or p.endswith("package.xml")]
        updates = [p for p in paths if p.startswith("uuv_mujoco/config/") or p.endswith(".yml")]
        check = dict(event=event, time=now(), dependencies=deps, configuration=updates,
                     modules=info["modules"], python=PYTHON.is_file())
        if PYTHON.is_file():
            p = subprocess.run([PYTHON, "-m", "pip", "check"], capture_output=True, timeout=45, env=clean_env())
            check["pip_check"] = p.returncode
        save(LOCAL / "environment.json", check)
        if deps or not check["python"] or check.get("pip_check"):
            print("Review dependency differences in .agent-local/environment.json and run make agent-setup.")
    print(f"Refreshed local handoff for {event} ({len(paths)} paths).")


@contextlib.contextmanager
def lock(action):
    # One heavy operation at a time, including tests launched by the watcher.
    with (LOCAL / "operation.lock").open("a+") as f:
        end = time.monotonic() + (0 if action == "watch-check" else 30)
        while True:
            try:
                fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
                break
            except BlockingIOError:
                if time.monotonic() >= end:
                    raise
                time.sleep(.25)
        yield


def execute(action, checks):
    if action == "pre-commit":
        precommit(checks)
    elif action == "pre-push":
        prepush(checks)
    elif action == "watch-check":
        paths = [p for p in sys.stdin.read().split("\0") if p]
        checks.selected(paths, quick=True)
    elif action in ("check", "test", "verify", "review"):
        paths, base = paths_from_request()
        if action == "review":
            review(paths, base)
            checks.record.update(paths=paths, **plan(paths, quick=False))
        elif action == "test" and not paths:
            checks.make(ROOT, "test")
        else:
            checks.selected(paths, quick=action == "check", base=base, tests_only=action == "test")
            if action == "verify":
                review(paths, base)
    elif action == "setup":
        if not PYTHON.is_file():
            checks.run("make", "setup", timeout=900)
        checks.environment(ROOT)
    elif action == "build":
        checks.build(ROOT)
    elif action in ("run", "integration"):
        checks.smoke(ROOT, action == "integration")
    elif action == "selftest":
        checks.selftest(ROOT)
    elif action in ("benchmark", "profile"):
        checks.measure(profile=action == "profile")
    elif action == "docs":
        _, base = paths_from_request()
        checks.make(ROOT, "docs-check", f"BASE={base}")
    else:
        raise ValueError("Unknown agent command")


def main(argv):
    os.chdir(ROOT)
    os.umask(0o077)
    action, *args = argv
    if action == "status":
        status()
        return 0
    dry = os.getenv("DRY_RUN") == "1"
    if dry and action in ("install", "uninstall", "watch", "handoff", "report"):
        print("Dry run, no changes:", action, git_hooks.status())
        return 0
    LOCAL.mkdir(exist_ok=True)
    if action == "hook":
        action, *args = args
        dry = False
        if action not in ("pre-commit", "pre-push"):
            hook(action, args)
            return 0
    if action == "watch":
        mode = os.getenv("MODE", "start")
        if mode != "once":
            print(json.dumps(watcher.control(mode)))
            if mode == "stop":
                save(LOCAL / "watch.paused", now())
            elif mode == "start":
                (LOCAL / "watch.paused").unlink(missing_ok=True)
            return 0
        action = "check"
    if action == "uninstall":
        watcher.control("stop")
    with lock(action):
        if action == "install":
            metadata(ROOT)
            prior = git_hooks.status()
            try:
                settings = git_hooks.install()
                sync("install")
                watch = watcher.control("start")
            except Exception:
                if not prior["installed"] and git_hooks.status()["installed"]:
                    git_hooks.uninstall()
                raise
            (LOCAL / "disabled").unlink(missing_ok=True)
            (LOCAL / "watch.paused").unlink(missing_ok=True)
            save(LOCAL / "installation.json", dict(time=now(), hooks=settings, watcher=watch))
            print("Active hooks:", settings["effective_hooks"], "watcher PID", watch["pid"])
            return 0
        if action == "uninstall":
            settings = git_hooks.uninstall()
            save(LOCAL / "disabled", now())
            print("Restored previous hook path:", settings["effective_hooks"])
            return 0
        if action in ("handoff", "report"):
            kind = "handoff" if action == "handoff" else os.getenv("KIND", "progress")
            info = sync(action)
            print(draft(kind, info, info["modules"], info["event_paths"]))
            return 0
        checks = Checks(action, snapshot(), dry)
        try:
            execute(action, checks)
        except BaseException as exc:
            checks.finish("failed", str(exc)[:1800])
            raise
        checks.finish("passed")
        if not dry and action not in ("pre-commit", "pre-push"):
            info = sync(action)
            if action in ("verify", "review"):
                for kind in ("commit", "pr", "review"):
                    draft(kind, info, checks.record.get("modules", []), checks.record["paths"])
            if action in ("test", "verify", "integration", "benchmark", "profile"):
                kind = "benchmark" if action in ("benchmark", "profile") else "test"
                draft(kind, info, info["modules"], info["event_paths"])
        print("DRY RUN" if dry else "PASS", action)
        return 0


def interrupted(*_):
    raise KeyboardInterrupt()


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, interrupted)
    try:
        sys.exit(main(sys.argv[1:]))
    except BlockingIOError:
        print("A check is in progress, retry after it finishes.", file=sys.stderr)
        sys.exit(75)
    except KeyboardInterrupt:
        sys.exit(130)
    except (RuntimeError, ValueError, OSError, subprocess.SubprocessError) as error:
        print(f"Agent failed: {error}", file=sys.stderr)
        sys.exit(1)
