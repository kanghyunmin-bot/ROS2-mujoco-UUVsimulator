"""Install worktree-scoped Git hooks while retaining the effective previous hooks."""
from __future__ import annotations

import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

EVENTS = ('pre-commit', 'commit-msg', 'post-commit', 'pre-push', 'post-merge', 'post-checkout')
NAME = 'uuv-agent-hooks'


def git(*args: str, check: bool = True) -> subprocess.CompletedProcess:
    """Run Git in the current worktree without changing global configuration."""
    return subprocess.run(['git', *args], capture_output=True, text=True, check=check)


def paths():
    root = Path(git('rev-parse', '--show-toplevel').stdout.strip()).resolve()
    git_dir = Path(git('rev-parse', '--absolute-git-dir').stdout.strip()).resolve()
    common = Path(git('rev-parse', '--path-format=absolute', '--git-common-dir').stdout.strip()).resolve()
    # Git's gitdir condition accepts a glob. Refuse surprising matches.
    if any(c in str(git_dir) for c in '*?[]\\\n\r'):
        raise RuntimeError('Cannot safely scope hook configuration to this Git directory')
    private = git_dir / NAME
    key = f'includeIf.gitdir:{git_dir}.path'
    return root, git_dir, common, private, key


def effective(root: Path, common: Path) -> Path:
    result = git('config', '--path', '--get', 'core.hooksPath', check=False)
    if result.returncode not in (0, 1):
        raise RuntimeError(result.stderr.strip())
    value = result.stdout.strip()
    return (root / value).resolve() if value else common / 'hooks'


def entries(key: str) -> list[str]:
    result = git('config', '--local', '--get-all', key, check=False)
    if result.returncode not in (0, 1):
        raise RuntimeError(result.stderr.strip())
    return result.stdout.splitlines()


def status() -> dict:
    """Return actual dispatch configuration without modifying it."""
    root, git_dir, common, private, key = paths()
    active = effective(root, common)
    include = str(private / 'include.gitconfig')
    present = include in entries(key)
    manifest = private / 'manifest.json'
    dispatcher = private / 'dispatch.py'
    links_ok = all((private / event).is_symlink() and os.readlink(private / event) == 'dispatch.py'
                   for event in EVENTS)
    installed = (present and active == private and manifest.is_file() and links_ok
                 and dispatcher.is_file() and os.access(dispatcher, os.X_OK))
    result = {'installed': installed, 'root': str(root), 'git_dir': str(git_dir),
              'effective_hooks': str(active), 'include_registered': present,
              'hook_links_valid': links_ok, 'agent_available': (root / 'scripts/automation/agent.py').is_file()}
    if manifest.is_file():
        result['previous_hooks'] = json.loads(manifest.read_text(encoding='utf-8'))['prior']
    return result


def _add_links(private: Path, prior: Path) -> None:
    events = set(EVENTS)
    if prior.is_dir():
        events.update(p.name for p in prior.iterdir()
                      if p.name not in {'dispatch.py', 'manifest.json', 'include.gitconfig'}
                      and p.is_file() and os.access(p, os.X_OK))
    for event in sorted(events):
        target = private / event
        if target.is_symlink() and os.readlink(target) == 'dispatch.py':
            continue
        if target.exists() or target.is_symlink():
            raise RuntimeError(f'Refusing to replace hook {target}')
        target.symlink_to('dispatch.py')


def install() -> dict:
    """Enable hooks only for this worktree and preserve the previous hook path."""
    root, git_dir, common, private, key = paths()
    include = private / 'include.gitconfig'
    registered = str(include) in entries(key)
    if registered:
        if not status()['installed']:
            raise RuntimeError('Worktree hook configuration is registered but not active; inspect Git config')
        manifest = json.loads((private / 'manifest.json').read_text(encoding='utf-8'))
        if manifest['root'] != str(root):
            raise RuntimeError('Worktree hook ownership does not match this checkout')
        # Reinstallation updates the owned dispatcher without replacing any user hook.
        shutil.copy2(root / 'hooks/dispatch.py', private / 'dispatch.py')
        _add_links(private, Path(manifest['prior']))
        return status()
    if private.exists():
        manifest_path = private / 'manifest.json'
        if not manifest_path.is_file():
            raise RuntimeError(f'Refusing to replace existing directory {private}')
        manifest = json.loads(manifest_path.read_text(encoding='utf-8'))
        if (manifest.get('root') != str(root) or manifest.get('git_dir') != str(git_dir)
                or effective(root, common) != Path(manifest['prior'])):
            raise RuntimeError('Inactive hooks do not match the current checkout and prior hook configuration')
        shutil.copy2(root / 'hooks/dispatch.py', private / 'dispatch.py')
        _add_links(private, Path(manifest['prior']))
        git('config', '--local', '--add', key, str(include))
        if not status()['installed']:
            git('config', '--local', '--fixed-value', '--unset-all', key, str(include), check=False)
            raise RuntimeError('Git did not activate the worktree-specific hooks; check configuration precedence')
        return status()
    prior = effective(root, common)
    private.mkdir(mode=0o700)
    configured = False
    try:
        shutil.copy2(root / 'hooks/dispatch.py', private / 'dispatch.py')
        manifest = {'root': str(root), 'git_dir': str(git_dir), 'prior': str(prior), 'events': EVENTS}
        (private / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n', encoding='utf-8')
        # Git writes its own quoting for paths containing spaces or punctuation.
        subprocess.run(['git', 'config', '--file', str(include), 'core.hooksPath', str(private)], check=True)
        _add_links(private, prior)
        git('config', '--local', '--add', key, str(include))
        configured = True
        if not status()['installed']:
            raise RuntimeError('Git did not activate the worktree-specific hooks; check configuration precedence')
    except BaseException:
        if configured:
            git('config', '--local', '--fixed-value', '--unset-all', key, str(include), check=False)
        shutil.rmtree(private)
        raise
    return status()


def uninstall() -> dict:
    """Remove the owned conditional include and restore the previous hook path."""
    root, git_dir, common, private, key = paths()
    include = private / 'include.gitconfig'
    if str(include) not in entries(key):
        return status()
    manifest = json.loads((private / 'manifest.json').read_text(encoding='utf-8'))
    if manifest['root'] != str(root) or manifest['git_dir'] != str(git_dir):
        raise RuntimeError('Refusing to remove hooks belonging to another checkout')
    git('config', '--local', '--fixed-value', '--unset-all', key, str(include))
    # Preserve any files in the private directory. They can contain user changes
    # and do not run without the conditional include. Reinstall verifies ownership.
    result = status()
    result['preserved_directory'] = str(private)
    return result
