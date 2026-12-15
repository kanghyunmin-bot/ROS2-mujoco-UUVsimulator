#!/usr/bin/env python3
"""Run the prior Git hook and the optional worktree automation hook."""
import json
import os
from pathlib import Path
import subprocess
import sys


def main():
    directory = Path(__file__).absolute().parent
    manifest = json.loads((directory / 'manifest.json').read_text(encoding='utf-8'))
    event = Path(sys.argv[0]).name
    root = Path(manifest['root'])
    prior = Path(manifest['prior']) / event
    # Pre-push and other hook streams must be delivered unchanged to both hooks.
    payload = sys.stdin.buffer.read() if event == 'pre-push' else None
    agent = root / 'scripts/automation/agent.py'

    def run_agent():
        if event not in manifest['events']:
            return 0
        if not agent.is_file():
            print('Agent hook unavailable in this checkout; previous hooks remain active.', file=sys.stderr)
            return 0
        return subprocess.run([sys.executable, str(agent), 'hook', event, *sys.argv[1:]],
                              input=payload, cwd=root).returncode

    # Validate before invoking Git LFS, which may upload objects in pre-push.
    if event == 'pre-push':
        code = run_agent()
        if code:
            return code
        if prior.is_file() and os.access(prior, os.X_OK):
            return subprocess.run([str(prior), *sys.argv[1:]], input=payload, cwd=root).returncode
        return 0

    prior_code = 0
    if prior.is_file() and os.access(prior, os.X_OK):
        prior_code = subprocess.run([str(prior), *sys.argv[1:]], input=payload, cwd=root).returncode
    if prior_code and event.startswith(('pre-', 'commit-msg', 'prepare-commit-msg')):
        return prior_code
    agent_code = run_agent()
    return prior_code or agent_code


if __name__ == '__main__':
    raise SystemExit(main())
