"""Tests for measurement provenance and regression decisions."""
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from scripts.automation import measure


class TestMeasure(unittest.TestCase):
    def test_conditions_reject_changed_scenario_device_input_and_host(self):
        metrics = {'scope': 'unpaced', 'scenario': 'cycle', 'device': 'cpu', 'input_sha256': 'a'}
        expected = measure.conditions(metrics, {'cpu': 'one'})
        for key, value in (('scenario', 'partial'), ('device', 'cuda'), ('input_sha256', 'b')):
            changed = dict(metrics, **{key: value})
            self.assertNotEqual(expected, measure.conditions(changed, {'cpu': 'one'}))
        self.assertNotEqual(expected, measure.conditions(metrics, {'cpu': 'two'}))

    def test_regression_screen_and_goal_are_independent(self):
        self.assertTrue(measure.gate(.45, .50)['performance_pass'])
        self.assertTrue(measure.gate(.45, .50)['goal_0_5ms_pass'])
        self.assertTrue(measure.gate(.55, .51)['performance_pass'])
        self.assertFalse(measure.gate(.55, .51)['goal_0_5ms_pass'])
        self.assertFalse(measure.gate(.56, .50)['performance_pass'])
        with self.assertRaises(ValueError):
            measure.gate(0, .5)

    def test_real_trajectory_comparison_marks_waterline_as_ungated(self):
        import numpy as np
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            first, second = root / 'first', root / 'second'
            first.mkdir()
            second.mkdir()
            state = np.zeros((2, 16))
            state[:, 0] = [.0005, .001]
            state[:, 4] = 1.
            pwm = np.full((1, 6), 1500)
            np.savez(first / 'trace.npz', state=state, pwm=pwm)
            changed = state.copy()
            changed[:, 1] = .001
            np.savez(second / 'trace.npz', state=changed, pwm=pwm)
            result = measure.compare_trace(first, second, 'partial')
            self.assertAlmostEqual(result['errors']['position_m'], .001)
            self.assertIsNone(result['passes'])
            self.assertIn('No established', result['reason'])
            self.assertTrue(measure.compare_trace(first, second, 'cycle')['passes'])
            np.savez(second / 'trace.npz', state=changed, pwm=pwm + 1)
            with self.assertRaisesRegex(ValueError, 'PWM'):
                measure.compare_trace(first, second, 'cycle')

    def test_gpu_sampler_records_device_wide_values_and_missing_tool(self):
        sampler = measure.GpuSampler(True)
        with patch.object(measure.subprocess, 'run', return_value=SimpleNamespace(stdout='GPU-id, NVIDIA test, 41, 512\n')):
            sampler.sample()
        self.assertEqual(sampler.samples[0]['utilization_pct'], 41.)
        self.assertEqual(sampler.samples[0]['vram_used_mib'], 512.)
        with patch.object(measure.subprocess, 'run', side_effect=FileNotFoundError()):
            sampler.loop()
        self.assertEqual(sampler.error, 'FileNotFoundError')
        self.assertEqual(measure.GpuSampler(False).finish()['status'], 'not requested')

    def test_atomic_json_and_svg(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'state.json'
            measure.atomic_json(path, {'status': 'first'})
            measure.atomic_json(path, {'status': 'second'})
            self.assertEqual(json.loads(path.read_text()), {'status': 'second'})
            self.assertEqual(list(Path(folder).glob('*.tmp')), [])
            image = path.with_suffix('.svg')
            measure.write_svg(image, [.31, .42])
            self.assertIn('0.420', image.read_text())
            self.assertIn('0.5 ms', image.read_text())


if __name__ == '__main__':
    unittest.main()
