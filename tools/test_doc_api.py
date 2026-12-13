import unittest
from contextlib import redirect_stdout
from io import StringIO

from check_doc_api import compare, python_api


class DocumentationContractTests(unittest.TestCase):
    def setUp(self):
        self.sample = 'def convert(z: float = 1.) -> float:\n    """Depth in metres."""\n    return -z'
        self.before = python_api("demo", self.sample)

    def test_implementation_change_preserves_signature(self):
        self.assertEqual(self.before, python_api("demo", self.sample.replace("-z", "abs(z)")))

    def test_undocumented_public_function(self):
        with self.assertRaisesRegex(ValueError, "missing a docstring"):
            python_api("demo", "def bad(): pass")

    def test_breaking_changes_need_migration_note(self):
        renamed = python_api("motion", self.sample)
        changed = python_api("demo", self.sample.replace("1.", "2."))
        with redirect_stdout(StringIO()):
            for after in ({}, renamed, changed):
                with self.assertRaisesRegex(ValueError, "migration"):
                    compare(self.before, after, False)
                compare(self.before, after, True)
            compare(self.before, {**self.before, **renamed}, False)

    def test_public_record_fields(self):
        api = python_api("data", 'class Sample:\n    """Sensor data."""\n    depth_m: float\n    _cache: int')
        self.assertIn("data.Sample.depth_m", api)
        self.assertNotIn("data.Sample._cache", api)
