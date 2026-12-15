"""Local, offline vehicle jobs for the station. No pilot commands or firmware access."""
from __future__ import annotations

import asyncio
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
from threading import Lock
from uuid import uuid4

ROOT = Path(__file__).resolve().parents[1]


class VehicleJobs:
    """Run one local child process group. Only complete runs appear in the library."""

    def __init__(self, workspace=None):
        self.root = Path(workspace or os.environ.get("UUV_VEHICLE_LAB") or ROOT / "logs/vehicle-lab").resolve()
        self.lock = Lock()
        self.process = self.job = self.log = None

    def _folder(self, name):
        if not isinstance(name, str) or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,79}", name):
            raise ValueError("Use a run name of 1–80 letters, digits, underscores or hyphens")
        folder = self.root / name
        if folder.is_symlink():
            raise ValueError("Vehicle folders cannot be symbolic links")
        return folder

    def _result(self, name):
        path = self._folder(name) / "result.json"
        if not path.is_file():
            raise ValueError("No completed run with this name")
        result = json.loads(path.read_text())
        if result.get("version") != 1 or result.get("name") != name:
            raise ValueError("Unrecognized vehicle result")
        return result

    def _selection(self):
        path = self.root / "selection.json"
        return json.loads(path.read_text()) if path.is_file() else dict(active=None, previous=None)

    def _refresh(self):
        if self.process is not None:
            code = self.process.poll()
            if code is not None:
                self.job["state"] = "completed" if code == 0 else "failed"
                self.process = None

    def _status(self):
        self._refresh()
        runs = []
        for path in sorted(self.root.glob("*/result.json"), reverse=True):
            try:
                record = self._result(path.parent.name)
                runs.append({k: record[k] for k in ("name", "vehicle", "kind", "device", "selected", "requires_review")})
            except (OSError, ValueError, KeyError, TypeError):
                continue
        if self.job and self.log and self.log.is_file():
            with self.log.open("rb") as stream:
                stream.seek(max(0, self.log.stat().st_size - 4096))
                self.job["log"] = stream.read().decode("utf-8", errors="replace")
        return dict(workspace=str(self.root), job=dict(self.job) if self.job else None,
                    runs=runs, **self._selection())

    def stop(self):
        if self.process is not None:
            if self.process.poll() is None:
                try:
                    os.killpg(self.process.pid, signal.SIGTERM)
                    self.process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    os.killpg(self.process.pid, signal.SIGKILL)
                    self.process.wait()
                except ProcessLookupError:
                    self.process.wait()
                self.job["state"] = "cancelled"
                self.process = None
            self._refresh()

    def _launch(self, action, name, arguments, *, module="tools.vehicle_lab", source=None):
        self.root.mkdir(exist_ok=True, parents=True)
        log = self.root / f".{name}-{action}-{uuid4().hex}.log"
        env = dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1", MKL_NUM_THREADS="1")
        with log.open("xb") as stream:
            self.process = subprocess.Popen(
                [sys.executable, "-u", "-m", module, *([action] if module == "tools.vehicle_lab" else []), *arguments],
                start_new_session=True, cwd=ROOT, env=env, stdin=subprocess.DEVNULL,
                stdout=stream, stderr=subprocess.STDOUT,
            )
        self.job, self.log = dict(name=name, action=action, state="running", source=source), log

    def handle(self, payload):
        if not isinstance(payload, dict):
            raise ValueError("Expected a JSON object")
        action = payload["action"]
        if action == "inspect":
            from tools.vehicle_inputs import inspect_source
            return inspect_source(ROOT / payload["source"], payload.get("overrides"), payload.get("mapping"))
        with self.lock:
            self._refresh()
            if action == "status":
                return self._status()
            if action == "result":
                return self._result(payload["name"])
            if action == "stop":
                self.stop()
                return self._status()
            if self.process:
                raise ValueError("A job is already running")
            if action in ("activate", "rollback"):
                selection = self._selection()
                name = selection["previous"] if action == "rollback" else payload["name"]
                if not name:
                    raise ValueError("No previous vehicle to restore")
                if self._result(name)["requires_review"]:
                    raise ValueError("Review the simulated contacts before using this vehicle")
                if name != selection["active"]:
                    tmp = self.root / f".selection-{uuid4().hex}"
                    tmp.write_text(json.dumps(dict(active=name, previous=selection["active"])))
                    tmp.replace(self.root / "selection.json")
            elif action == "draft":
                name = payload["name"]
                self._folder(name)  # Validate the identifier without accepting paths.
                self.root.mkdir(exist_ok=True, parents=True)
                inputs = self.root / "inputs"
                if inputs.is_symlink():
                    raise ValueError("Inputs directory cannot be a symbolic link")
                inputs.mkdir(exist_ok=True)
                output = inputs / name
                if output.is_symlink():
                    raise ValueError("Input folders cannot be symbolic links")
                if output.exists():
                    raise ValueError("Input name already used. Choose a new name")
                model = payload.get("model")
                if not isinstance(model, str) or not model.strip():
                    raise ValueError("Enter a model path")
                arguments = [str(ROOT / model), "--output", str(output), "--name", name]
                for key in ("train", "holdout"):
                    values = payload.get(key, [])
                    if not isinstance(values, list) or any(not isinstance(v, str) for v in values):
                        raise ValueError(f"{key} must be a list of NAME=PATH entries")
                    for value in values:
                        arguments.extend(["--" + key, value])
                for key, option in (("scale", "--scale-m"), ("frame", "--frame"), ("template", "--template")):
                    value = payload.get(key)
                    if value is not None and value != "":
                        if not isinstance(value, (str, int, float)) or isinstance(value, bool):
                            raise ValueError(f"Invalid {key}")
                        arguments.extend([option, str(value)])
                self._launch(action, name, arguments, module="tools.vehicle_draft", source=str(output))
            elif action == "build":
                name = payload["name"]
                output = self._folder(name)
                if output.exists():
                    raise ValueError("Run name already used. Choose a new name")
                source = (ROOT / payload["source"]).resolve()
                self._launch(action, name, [
                    str(source), "--output", str(output), "--device", payload.get("device", "cpu"),
                    "--jobs", str(int(payload.get("jobs", 2))), "--evaluations", str(int(payload.get("evaluations", 35))),
                    "--mapping", json.dumps(payload.get("mapping") or {}, allow_nan=False),
                    "--overrides", json.dumps(payload.get("overrides") or {}, allow_nan=False),
                ])
            elif action == "replay":
                name = payload.get("name") or self._selection()["active"]
                self._result(name)
                self._launch(action, name, [str(self._folder(name))])
            else:
                raise ValueError("Unknown calibration action")
            return self._status()

    async def websocket(self, ws):
        async for message in ws:
            request_id = None
            try:
                payload = json.loads(message)
                if not isinstance(payload, dict):
                    raise ValueError("Expected a JSON object")
                request_id = payload.get("id")
                data = await asyncio.to_thread(self.handle, payload)
                reply = json.dumps(dict(id=request_id, ok=True, data=data), allow_nan=False)
            except Exception as exc:
                reply = json.dumps(dict(id=request_id, ok=False, error=str(exc)[:1500]))
            await ws.send(reply)
