"""Debounced source watcher for a single checkout. No system service required."""
from __future__ import annotations

import fcntl
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from workspace import ROOT, LOCAL, names, now, read, save

STATE = LOCAL / "watch.json"
STOP = LOCAL / "watch.stop"
LOCK = LOCAL / "watch.lock"
SCRIPT = Path(__file__).resolve()
IGNORED = {".git", ".omx", ".agent-local", ".pytest_cache", ".docs-build", "__pycache__",
           "dist", "build", "install", "log", "logs", "output", "outputs", "node_modules",
           "venv", "generated", "test_artifacts", ".cache", ".mypy_cache", ".ruff_cache"}


def files():
    result = {}
    for name in names("ls-files", "--cached", "--others", "--exclude-standard"):
        path = Path(name)
        if any(c in IGNORED or c.startswith(".venv") for c in path.parts):
            continue
        if path.suffix in (".log", ".pyc", ".swp", ".tmp") or name.endswith("~"):
            continue
        try:
            stat = path.lstat()
            result[name] = (stat.st_mtime_ns, stat.st_size, stat.st_ino)
        except FileNotFoundError:
            pass
    return result


def active():
    if not LOCK.is_file():
        return False
    with LOCK.open() as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return True
    return False


def control(mode):
    if mode == "status":
        return {"active": active(), **read(STATE, {})}
    if mode == "start":
        if not active():
            log = LOCAL / "watch.log"
            if log.exists() and log.stat().st_size > 512000:
                log.replace(LOCAL / "watch.previous.log")
            with log.open("ab") as out:
                process = subprocess.Popen([sys.executable, "-u", str(SCRIPT)], cwd=ROOT,
                                           stdin=subprocess.DEVNULL, stdout=out, stderr=out,
                                           start_new_session=True, close_fds=True)
            for _ in range(100):
                if active() and read(STATE, {}).get("pid") == process.pid:
                    break
                if process.poll() is not None:
                    break
                time.sleep(.05)
            if not active():
                raise RuntimeError("Watcher did not start. Inspect .agent-local/watch.log.")
    elif mode == "stop":
        if active():
            STOP.touch()
            for _ in range(160):
                if not active():
                    break
                time.sleep(.05)
            if active():
                raise RuntimeError("Watcher is finishing a check. Inspect .agent-local/watch.log.")
    else:
        raise ValueError("Use MODE=start, stop, once or status")
    return control("status")


def watch():
    lock = LOCK.open("a")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        return
    STOP.unlink(missing_ok=True)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: STOP.touch())
    previous = files()
    info = {"pid": os.getpid(), "started": now(), "checks": 0}
    save(STATE, info)
    pending = set()
    due = 0.
    try:
        while not STOP.exists() and SCRIPT.exists():
            time.sleep(.65)
            current = files()
            delta = {p for p in current.keys() | previous.keys() if current.get(p) != previous.get(p)}
            previous = current
            if delta:
                pending.update(delta)
                due = time.monotonic() + .9
            if not pending or time.monotonic() < due or STOP.exists():
                continue
            command = [sys.executable, "scripts/automation/agent.py", "watch-check"]
            with subprocess.Popen(command, stdin=subprocess.PIPE, text=True, start_new_session=True) as child:
                child.stdin.write("\0".join(sorted(pending)))
                child.stdin.close()
                while child.poll() is None:
                    if STOP.exists():
                        child.terminate()
                        break
                    time.sleep(.2)
            if child.returncode == 75:  # Another validation owns the worktree.
                due = time.monotonic() + 2
                continue
            info.update(checks=info["checks"] + 1, last_check=now(), files=sorted(pending),
                        returncode=child.returncode)
            save(STATE, info)
            pending.clear()
            log = LOCAL / "watch.log"
            if log.stat().st_size > 1024 * 1024:
                with log.open("rb") as src:
                    src.seek(-512000, 2)
                    save(LOCAL / "watch.previous.log", src.read().decode(errors="replace"))
                log.write_text("")
    finally:
        info.update(stopped=now())
        save(STATE, info)
        STOP.unlink(missing_ok=True)
        lock.close()


if __name__ == "__main__":
    watch()
