"""Exercise real Git hook events in isolated repositories."""
import contextlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

import git_hooks

SOURCE = Path(__file__).resolve().parents[2]


@contextlib.contextmanager
def cwd(path):
    old = Path.cwd()
    os.chdir(path)
    try:
        yield
    finally:
        os.chdir(old)


class HooksTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(prefix='uuv hooks ')
        self.addCleanup(self.tmp.cleanup)
        self.base = Path(self.tmp.name)
        self.root = self.base / 'checkout'
        self.gitdir = self.base / 'separate git'
        subprocess.run(['git', 'init', '-q', '--separate-git-dir', str(self.gitdir), str(self.root)], check=True)
        self.call('config', 'user.email', 'local@example.invalid')
        self.call('config', 'user.name', 'Local Test')
        self.hooks = self.gitdir / 'hooks'
        self.log = self.base / 'events.jsonl'
        self.script = '''#!/usr/bin/env python3
import json, os, pathlib, sys
name = pathlib.Path(sys.argv[0]).name
payload = sys.stdin.read() if name == 'pre-push' else ''
with open(os.environ['HOOK_LOG'], 'a') as stream:
    stream.write(json.dumps(['old', name, sys.argv[1:], payload]) + '\\n')
'''
        for name in ('pre-commit', 'post-commit', 'pre-push', 'post-checkout', 'prepare-commit-msg'):
            (self.hooks / name).write_text(self.script)
            (self.hooks / name).chmod(0o755)
        (self.root / 'hooks').mkdir()
        shutil.copy2(SOURCE / 'hooks/dispatch.py', self.root / 'hooks/dispatch.py')
        (self.root / 'scripts/automation').mkdir(parents=True)
        (self.root / 'scripts/automation/agent.py').write_text('''import json, os, sys
payload = sys.stdin.read() if sys.argv[2] == 'pre-push' else ''
with open(os.environ['HOOK_LOG'], 'a') as stream:
    stream.write(json.dumps(['agent', sys.argv[2], sys.argv[3:], payload]) + '\\n')
if os.environ.get('REJECT_EVENT') == sys.argv[2]:
    raise SystemExit(1)
''')
        self.env = dict(os.environ, HOOK_LOG=str(self.log))

    def call(self, *args, check=True, **kwargs):
        return subprocess.run(['git', *args], cwd=self.root, env=getattr(self, 'env', None),
                              capture_output=True, text=True, check=check, **kwargs)

    def events(self):
        return [json.loads(row) for row in self.log.read_text().splitlines()]

    def test_install_commit_push_chain_and_remove(self):
        with cwd(self.root):
            self.assertFalse(git_hooks.status()['installed'])
            self.assertTrue(git_hooks.install()['installed'])
            self.assertTrue(git_hooks.install()['installed'])
            self.assertEqual(len(git_hooks.entries(git_hooks.paths()[-1])), 1)
            (self.root / 'file.txt').write_text('a\n')
            self.call('add', 'file.txt')
            self.call('commit', '-qm', 'First')
            self.assertIn(['old', 'pre-commit', [], ''], self.events())
            self.assertIn(['agent', 'pre-commit', [], ''], self.events())
            self.assertTrue(any(e[:2] == ['old', 'prepare-commit-msg'] for e in self.events()))
            self.assertTrue(any(e[:2] == ['agent', 'post-commit'] for e in self.events()))
            bare = self.base / 'remote.git'
            subprocess.run(['git', 'init', '-q', '--bare', str(bare)], check=True)
            self.env['REJECT_EVENT'] = 'pre-push'
            result = self.call('push', str(bare), 'HEAD:refs/heads/test', check=False)
            self.assertNotEqual(result.returncode, 0)
            self.assertFalse(any(e[:2] == ['old', 'pre-push'] for e in self.events()))
            del self.env['REJECT_EVENT']
            self.log.unlink()
            self.call('push', str(bare), 'HEAD:refs/heads/test')
            push = [e for e in self.events() if e[1] == 'pre-push']
            self.assertEqual([e[0] for e in push], ['agent', 'old'])
            self.assertEqual(push[0][2:], push[1][2:])
            self.assertIn('refs/heads/test', push[0][3])
            original = git_hooks.uninstall()
            self.assertFalse(original['installed'])
            self.assertEqual(Path(original['effective_hooks']), self.hooks)
            self.assertTrue(git_hooks.install()['installed'])
            self.assertFalse(git_hooks.uninstall()['installed'])

    def test_relative_existing_hooks_path_is_preserved(self):
        relative = self.root / 'existing-hooks'
        shutil.copytree(self.hooks, relative)
        self.call('config', 'core.hooksPath', 'existing-hooks')
        with cwd(self.root):
            info = git_hooks.install()
            self.assertEqual(info['previous_hooks'], str(relative))
            (self.root / 'file.txt').write_text('a\n')
            self.call('add', 'file.txt')
            self.call('commit', '-qm', 'Relative hooks')
            self.assertTrue(any(e[:2] == ['old', 'pre-commit'] for e in self.events()))
            self.assertEqual(git_hooks.uninstall()['effective_hooks'], str(relative))

    def test_conditional_config_does_not_affect_a_sibling_worktree(self):
        with cwd(self.root):
            # Build the minimal linked-worktree metadata to test Git's gitdir
            # condition without modifying any real worktree registration.
            sibling = self.base / 'sibling'
            sibling.mkdir()
            sibling_git = self.gitdir / 'worktrees' / 'sibling'
            sibling_git.mkdir(parents=True)
            (sibling_git / 'commondir').write_text('../..\n')
            (sibling_git / 'HEAD').write_text('ref: refs/heads/master\n')
            (sibling / '.git').write_text(f'gitdir: {sibling_git}\n')
            git_hooks.install()
            unrelated = subprocess.run(['git', '-C', str(sibling), 'config', '--get', 'core.hooksPath'],
                                       capture_output=True, text=True)
            self.assertEqual(unrelated.returncode, 1, unrelated.stderr)
            own = self.call('config', '--get', 'core.hooksPath')
            self.assertEqual(Path(own.stdout.strip()), self.gitdir / git_hooks.NAME)
            git_hooks.uninstall()

    def test_failure_blocks_commit_and_absent_agent_preserves_prior(self):
        with cwd(self.root):
            git_hooks.install()
            (self.root / 'file.txt').write_text('a\n')
            self.call('add', 'file.txt')
            self.env['REJECT_EVENT'] = 'pre-commit'
            result = self.call('commit', '-qm', 'Blocked', check=False)
            self.assertNotEqual(result.returncode, 0)
            self.assertNotEqual(self.call('rev-parse', '--verify', 'HEAD', check=False).returncode, 0)
            (self.root / 'scripts/automation/agent.py').unlink()
            self.call('commit', '-qm', 'Allowed')
            self.assertTrue(any(e[:2] == ['old', 'post-commit'] for e in self.events()))


if __name__ == '__main__':
    unittest.main()
