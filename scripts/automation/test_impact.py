"""Exercise change selection and source checks against isolated file trees."""
from pathlib import Path
import tempfile
import unittest

from impact import inspect_files, plan


class ImpactTests(unittest.TestCase):
    def test_physics_and_communication_select_distinct_checks(self):
        physics = plan(['uuv_mujoco/physics/warp_displacement.py'], quick=False)
        self.assertIn('physics', physics['modules'])
        self.assertIn('tests/test_warp_displacement.py', physics['tests'])
        self.assertIn('benchmark', physics['actions'])
        sensor = plan(['uuv_mujoco/bridge/free_joint_input.py'], quick=False)
        self.assertIn('communication', sensor['modules'])
        self.assertIn('integration', sensor['actions'])
        self.assertIn('tests/test_rigid_sensors.py', sensor['tests'])

    def test_quick_excludes_gpu_and_expensive_actions(self):
        result = plan(['uuv_mujoco/physics/warp_displacement.py', 'docx/index.md',
                       'uuv_mujoco/bridge/free_joint_input.py'], quick=True)
        self.assertFalse({'benchmark', 'cuda', 'docs', 'integration'} & set(result['actions']))
        self.assertFalse(any('cuda' in test or 'warp_' in test for test in result['tests']))
        self.assertIn('tests/test_displacement.py', result['tests'])

    def test_build_inputs_trigger_only_a_bounded_build_on_save(self):
        result = plan(['Makefile'], quick=True)
        self.assertEqual(result['actions'], ['build'])
        self.assertNotIn('build', plan(['README.md'], quick=True)['actions'])

    def test_cad_quick_checks_do_not_run_gpu_in_same_file(self):
        selected = plan(['uuv_mujoco/sim/runtime/model_runtime_setup.py'], quick=True)['tests']
        self.assertIn('tests/test_blue_displacement.py::test_tilted_cad_complement_and_volume_moments', selected)
        self.assertNotIn('tests/test_blue_displacement.py', selected)

    def test_generated_paths_and_unknown_source(self):
        self.assertEqual(plan(['.agent-local/output.json', '.venv/lib/x.py',
                               'uuv_mujoco/generated/foo.py'], quick=False)['modules'], [])
        self.assertIn('full', plan(['custom_domain/mystery.foo'], quick=False)['actions'])

    def test_valid_files_and_invalid_contents(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / 'ok.py').write_text('def function(value):\n    return value + 1\n')
            (root / 'ok.json').write_text('{"value": 1}\n')
            (root / 'target.md').write_text('# Target\n')
            (root / 'ok.md').write_text('[Target](target.md#section)\n')
            self.assertEqual(inspect_files(root, ['ok.py', 'ok.json', 'ok.md']), [])
            (root / 'bad.py').write_text('def broken(:\n    pass\n')
            (root / 'bad.json').write_text('{ broken }\n')
            (root / 'bad.md').write_text('[Missing](missing.md)\n![Missing image](absent.png)\n')
            (root / 'conflict.txt').write_text('<<<<<<< HEAD\none\n=======\ntwo\n>>>>>>> other\n')
            (root / 'secret.txt').write_text('api_key = "' + 'x' * 30 + '"\n')
            (root / 'space.py').write_text('x = 1 \n')
            result = inspect_files(root, ['bad.py', 'bad.json', 'bad.md', 'conflict.txt', 'secret.txt', 'space.py'])
            for token in ('invalid Python', 'invalid JSON', 'missing local link', 'merge marker',
                          'credential', 'trailing whitespace'):
                self.assertTrue(any(token in item for item in result), (token, result))
            self.assertTrue(any('absent.png' in item for item in result))
            self.assertFalse(any('x' * 30 in item for item in result))

    def test_sensitive_files_without_source_extensions_are_blocked(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for name in ('.env', 'id_rsa', 'local.pem', 'service.key', 'custom.config'):
                text = 'api_key = "' + 'a' * 31 + '"'
                (root / name).write_text(text)
                result = inspect_files(root, [name])
                self.assertTrue(any('credential' in err for err in result), name)
                self.assertNotIn(text, str(result))

    def test_docs_external_links_code_blocks_and_deleted_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / 'a.md').write_text('[Web](https://example.com/a)\n[Self](#top)\n```md\n[Example](missing.md)\n```\n')
            self.assertEqual(inspect_files(root, ['a.md', 'deleted.py']), [])

    def test_rejects_non_english_and_oversized_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / 'bad.txt').write_text(chr(0xAC00) + '\n')
            (root / 'large.bin').write_bytes(b'x' * (10 * 1024 * 1024 + 1))
            errors = inspect_files(root, ['bad.txt', 'large.bin'])
            self.assertTrue(any('English' in x for x in errors))
            self.assertTrue(any('10 MiB' in x for x in errors))


if __name__ == '__main__':
    unittest.main()
