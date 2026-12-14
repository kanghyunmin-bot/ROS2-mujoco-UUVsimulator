"""Collect fresh, paired simulator runs without treating missing metrics as zero.

Commands must execute the simulator directly for native process metrics. A
container/remote launcher must declare launcher_only, which makes simulator
resource fields unavailable. No installation, license acceptance or model
conversion is performed. Conditions are declarations: matching hashes cannot
prove that an adapter implements the declared physical model.
"""

import argparse
import csv
import hashlib
import io
import json
import math
import os
from pathlib import Path
import queue
import shutil
import signal
import subprocess
import threading
import time

PREFIX = "PLATFORM_METRICS="
CONDITIONS = {"vehicle", "geometry_sha256", "physical_parameters_sha256", "input_sha256", "initial_state", "timestep_s", "duration_s", "warmup_s", "sensors", "rendering", "control_path"}


def digest(value):
    """Hash canonical finite JSON, preserving declared units and conditions."""
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()).hexdigest()


def validate_manifest(manifest):
    """Reject unmatched conditions, repeat sets, configs and ambiguous commands."""
    if manifest.get("schema_version") != 1 or manifest.get("purpose") not in ("comparison", "smoke"):
        raise ValueError("schema_version=1 and purpose comparison/smoke are required")
    conditions = manifest.get("conditions", {})
    if set(conditions) != CONDITIONS:
        raise ValueError(f"conditions must contain exactly {sorted(CONDITIONS)}")
    for name in ("timestep_s", "duration_s", "warmup_s"):
        value = conditions[name]
        if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value) or value < 0 or (name != "warmup_s" and value == 0):
            raise ValueError(f"invalid {name}")
    for name in ("geometry_sha256", "physical_parameters_sha256", "input_sha256"):
        value = conditions[name]
        if not isinstance(value, str) or len(value) != 64 or any(x not in "0123456789abcdef" for x in value):
            raise ValueError(f"{name} must be a lowercase SHA-256")
    identity = digest(conditions)
    runs, identifiers, repeats = manifest.get("runs", []), set(), {}
    if not runs:
        raise ValueError("at least one run is required")
    for run in runs:
        label = run.get("id", "")
        if not isinstance(label, str) or not label or any(c not in "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-_" for c in label) or label in identifiers:
            raise ValueError("run ids must be unique safe file names")
        identifiers.add(label)
        if digest(run.get("conditions")) != identity:
            raise ValueError(f"unpaired conditions in {label}")
        platform, repeat = run.get("platform"), run.get("repeat")
        if not isinstance(platform, str) or not platform or isinstance(repeat, bool) or not isinstance(repeat, int) or repeat < 1:
            raise ValueError("platform and positive integer repeat are required")
        if repeat in repeats.setdefault(platform, set()):
            raise ValueError("duplicate platform repeat")
        repeats[platform].add(repeat)
        command = run.get("command")
        if not isinstance(command, list) or not command or any(not isinstance(x, str) or not x for x in command):
            raise ValueError("command must be a nonempty argv list, not shell text")
        cwd = Path(run.get("cwd", ""))
        config = Path(run.get("configuration_path", ""))
        if not cwd.is_absolute() or not cwd.is_dir() or not config.is_absolute() or not config.is_file():
            raise ValueError("cwd and configuration_path must be existing absolute paths")
        if hashlib.sha256(config.read_bytes()).hexdigest() != run.get("configuration_sha256"):
            raise ValueError("configuration hash mismatch")
        if run.get("process_scope") not in ("native_tree", "launcher_only"):
            raise ValueError("declare process_scope native_tree or launcher_only")
        timeout = run.get("timeout_s")
        if isinstance(timeout, bool) or not isinstance(timeout, (float, int)) or not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("timeout_s must be finite and positive")
        if not isinstance(run.get("ready_marker"), str) or not run["ready_marker"]:
            raise ValueError("ready_marker is required; startup remains missing if not observed")
    if manifest["purpose"] == "comparison" and (len(repeats) < 2 or len({tuple(sorted(x)) for x in repeats.values()}) != 1):
        raise ValueError("comparison needs at least two platforms with identical repeat sets")
    return identity


def missing(reason):
    return {"value": None, "reason": reason}


def measured(value, scope):
    return {"value": value, "scope": scope}


def process_tree(root):
    """Read Linux descendants; short-lived processes between samples can be missed."""
    pending, found = [root], set()
    while pending:
        pid = pending.pop()
        if pid in found:
            continue
        found.add(pid)
        try:
            pending.extend(int(x) for x in Path(f"/proc/{pid}/task/{pid}/children").read_text().split())
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            pass
    return found


def rss_mib(pids):
    values = []
    for pid in pids:
        try:
            fields = Path(f"/proc/{pid}/statm").read_text().split()
            values.append(int(fields[1]) * os.sysconf("SC_PAGE_SIZE") / 2**20)
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            pass
    return sum(values) if values else None


def gpu_memory(pids):
    """Return compute-process VRAM only; graphics-only contexts are not covered."""
    if shutil.which("nvidia-smi") is None:
        return None, "nvidia-smi unavailable"
    try:
        result = subprocess.run(["nvidia-smi", "--query-compute-apps=pid,used_gpu_memory", "--format=csv,noheader,nounits"], capture_output=True, text=True, timeout=2)
        if result.returncode:
            return None, "nvidia-smi query failed"
        total = 0.0
        for row in csv.reader(io.StringIO(result.stdout)):
            if len(row) == 2 and int(row[0].strip()) in pids:
                memory = float(row[1].strip())
                if not math.isfinite(memory) or memory < 0:
                    raise ValueError("invalid VRAM measurement")
                total += memory
        return total, None
    except (ValueError, OSError, subprocess.TimeoutExpired):
        return None, "nvidia-smi returned unavailable/non-numeric data or timed out"


def percentile(values, q):
    ordered = sorted(values)
    point = (len(ordered) - 1) * q
    low = int(point)
    high = min(low + 1, len(ordered) - 1)
    return ordered[low] + (ordered[high] - ordered[low]) * (point - low)


def adapter_metrics(payload, identity, conditions):
    """Accept explicit measured windows; never substitute total command wall time."""
    names = ("steps_per_s", "rtf", "compute_ms", "deadline_misses", "sensor_drops", "control_latency_ms", "sensor_latency_ms")
    result = {name: missing("adapter did not emit this measurement") for name in names}
    if payload is None:
        return result
    if not isinstance(payload, dict) or payload.get("condition_sha256") != identity:
        raise ValueError("adapter did not attest the paired conditions")
    if not math.isclose(payload.get("warmup_s", -1), conditions["warmup_s"], abs_tol=1e-9):
        raise ValueError("adapter warmup differs")
    steps, simulated, wall = payload.get("steps"), payload.get("simulated_seconds"), payload.get("wall_seconds")
    if isinstance(steps, bool) or not isinstance(steps, int) or steps < 1:
        raise ValueError("adapter steps must be a positive integer")
    if any(isinstance(x, bool) or not isinstance(x, (float, int)) or not math.isfinite(x) or x <= 0 for x in (simulated, wall)):
        raise ValueError("adapter window must be finite and positive")
    if abs(simulated - conditions["duration_s"]) > conditions["timestep_s"] * .51 or not math.isclose(steps * conditions["timestep_s"], simulated, rel_tol=1e-9, abs_tol=1e-9):
        raise ValueError("adapter measured duration/steps differ from manifest")
    result["steps_per_s"] = measured(steps / wall, "adapter measured window after warmup")
    result["rtf"] = measured(simulated / wall, "adapter measured window after warmup")
    for name in ("compute_ms", "control_latency_ms", "sensor_latency_ms"):
        samples = payload.get(name)
        if samples is not None:
            if not isinstance(samples, list) or not samples or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) or x < 0 for x in samples):
                raise ValueError(f"invalid {name} samples")
            if name == "compute_ms" and len(samples) != steps:
                raise ValueError("compute_ms must include every measured step")
            result[name] = measured({"n": len(samples), **{f"p{p}": percentile(samples, p / 100) for p in (50, 95, 99)}}, "adapter measured samples, milliseconds")
    for name in ("deadline_misses", "sensor_drops"):
        value = payload.get(name)
        if value is not None:
            if isinstance(value, bool) or not isinstance(value, int) or value < 0 or (name == "deadline_misses" and value > steps):
                raise ValueError(f"invalid {name}")
            result[name] = measured(value, "adapter reported count in measured window")
    return result


def collect_run(run, conditions, identity, directory, interval=.25, monitor_gpu=False):
    """Run one bounded command in its own session; preserve fresh logs/samples."""
    started = time.monotonic()
    env = {**os.environ, "UUV_COMPARISON_CONDITION_SHA256": identity}
    try:
        if hashlib.sha256(Path(run["configuration_path"]).read_bytes()).hexdigest() != run["configuration_sha256"]:
            raise ValueError("configuration changed after manifest validation")
        proc = subprocess.Popen(run["command"], cwd=run["cwd"], env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True)
    except (OSError, ValueError) as exc:
        reason = f"launch failed: {exc}"
        (directory / f"{run['id']}.log").write_text(reason + "\n")
        return {"id": run["id"], "platform": run["platform"], "repeat": run["repeat"], "condition_sha256": identity, "valid": False, "returncode": None, "timed_out": False, "launch_error": reason, "metrics": adapter_metrics(None, identity, conditions), **{name: missing(reason) for name in ("startup_s", "cpu_seconds", "cpu_percent_one_core", "peak_tree_rss_mib", "peak_compute_vram_mib", "gpu_utilization_percent")}}
    lines = queue.Queue()
    def reader():
        for line in proc.stdout:
            lines.put((time.monotonic() - started, line))
    thread = threading.Thread(target=reader, daemon=True)
    thread.start()
    samples, peak_rss, peak_gpu, gpu_reason = [], None, None, "GPU monitoring not requested"
    timeout, usage, status = False, None, None
    next_sample = started
    while status is None:
        now = time.monotonic()
        if now >= next_sample:
            pids = process_tree(proc.pid)
            rss = rss_mib(pids)
            vram, gpu_reason = gpu_memory(pids) if monitor_gpu else (None, gpu_reason)
            peak_rss = max(peak_rss or 0., rss) if rss is not None else peak_rss
            peak_gpu = max(peak_gpu or 0., vram) if vram is not None else peak_gpu
            samples.append({"elapsed_s": now - started, "pids": sorted(pids), "tree_rss_mib": rss, "compute_vram_mib": vram})
            next_sample = now + interval
        pid, code, child_usage = os.wait4(proc.pid, os.WNOHANG)
        if pid:
            status, usage = code, child_usage
            break
        if now - started > run["timeout_s"]:
            timeout = True
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            _, status, usage = os.wait4(proc.pid, 0)
            break
        time.sleep(min(.02, interval))
    proc.returncode = os.waitstatus_to_exitcode(status)
    thread.join(timeout=2)
    proc.stdout.close()
    elapsed = time.monotonic() - started
    output, ready, payloads = [], None, []
    while not lines.empty():
        at, line = lines.get()
        output.append(line)
        if ready is None and run["ready_marker"] in line:
            ready = at
        if line.startswith(PREFIX):
            payloads.append(line[len(PREFIX):])
    (directory / f"{run['id']}.log").write_text("".join(output))
    native = run["process_scope"] == "native_tree"
    report = {"id": run["id"], "platform": run["platform"], "version": run.get("version", "unrecorded"), "repeat": run["repeat"], "condition_sha256": identity, "command": run["command"], "configuration_sha256": run["configuration_sha256"], "returncode": proc.returncode, "timed_out": timeout, "command_wall_s": elapsed, "startup_s": measured(ready, "spawn to observed ready marker, includes pipe delivery") if ready is not None else missing("ready marker not observed"), "cpu_seconds": measured(usage.ru_utime + usage.ru_stime, "Linux wait4 child resource usage, whole command including startup") if native else missing("launcher resources are not simulator resources"), "peak_tree_rss_mib": measured(peak_rss, "sampled descendant RSS sum; shared pages may count multiple times") if native and peak_rss is not None else missing("launcher-only scope or no successful /proc sample"), "peak_compute_vram_mib": measured(peak_gpu, "sampled nvidia-smi compute-process VRAM for observed process tree") if native and peak_gpu is not None else missing(gpu_reason if native else "launcher resources are not simulator resources"), "gpu_utilization_percent": missing("no equivalent per-process GPU utilization measurement implemented"), "resource_samples": samples}
    report["cpu_percent_one_core"] = measured(100 * (usage.ru_utime + usage.ru_stime) / elapsed, "wait4 CPU seconds / whole command wall seconds; 100% is one CPU core") if native else missing("launcher-only scope")
    try:
        if len(payloads) > 1:
            raise ValueError("adapter emitted multiple final metric records")
        report["metrics"] = adapter_metrics(json.loads(payloads[0]) if payloads else None, identity, conditions)
        report["valid"] = proc.returncode == 0 and not timeout
    except (ValueError, TypeError) as exc:
        report["metrics_error"], report["valid"] = str(exc), False
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("validate", "run"))
    parser.add_argument("manifest", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--sample-interval", type=float, default=.25)
    parser.add_argument("--gpu", action="store_true")
    args = parser.parse_args()
    manifest = json.loads(args.manifest.read_text())
    identity = validate_manifest(manifest)
    if not math.isfinite(args.sample_interval) or args.sample_interval < .05:
        parser.error("sample interval must be finite and at least .05 seconds")
    if args.action == "validate":
        print(json.dumps({"valid": True, "purpose": manifest["purpose"], "condition_sha256": identity, "runs": len(manifest["runs"])}))
        return
    if args.output is None:
        parser.error("--output is required for run")
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output / "manifest.json").write_text(json.dumps(manifest, indent=2, allow_nan=False) + "\n")
    reports = [collect_run(run, manifest["conditions"], identity, args.output, args.sample_interval, args.gpu) for run in manifest["runs"]]
    result = {"purpose": manifest["purpose"], "condition_sha256": identity, "comparable": manifest["purpose"] == "comparison" and all(x["valid"] and "metrics_error" not in x and x.get("metrics", {}).get("rtf", {}).get("value") is not None for x in reports), "measurement_note": "resource samples cover whole commands; adapter timing windows exclude declared warmup; conditions attestations require physical audit", "reports": reports}
    (args.output / "results.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print(json.dumps({"output": str(args.output), "comparable": result["comparable"], "valid_runs": sum(x["valid"] for x in reports)}))
    if not all(x["valid"] for x in reports):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
