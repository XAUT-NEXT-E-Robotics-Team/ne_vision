"""Build wizard regression tests; no vision SDKs or build required."""
import importlib.util
import itertools
import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location('wizard', Path(__file__).resolve().parents[1] / 'configure.py')
wizard = importlib.util.module_from_spec(spec)
spec.loader.exec_module(wizard)


class WizardTests(unittest.TestCase):
    def test_all_combinations(self):
        directories = set()
        for backend, targets, kind, mode in itertools.product(
                ['default', 'ov', 'trt', 'rknn'], [['simulation'], ['reality'], ['simulation', 'reality']],
                ['Release', 'Debug', 'RelWithDebInfo', 'MinSizeRel'], ['symlink', 'copy']):
            values = dict(backend=[backend], targets=targets, build_type=[kind], install=[mode])
            preset, _ = wizard.make_presets(values)
            cache = preset['cacheVariables']
            self.assertEqual(cache['ADAPTER_ENABLE_NE_VISION_GD'], 'ON' if 'simulation' in targets else 'OFF')
            for flag in ['ADAPTER_ENABLE_NE_VISION_REALITY', 'DRIVER_ENABLE_NE_SERIAL_DRIVER', 'DRIVER_ENABLE_NE_HIK_DRIVER']:
                self.assertEqual(cache[flag], 'ON' if 'reality' in targets else 'OFF')
            self.assertEqual(cache['CMAKE_BUILD_TYPE'], kind)
            self.assertEqual(cache['USE_SYMLINK_INSTALL'], 'ON' if mode == 'symlink' else 'OFF')
            directories.add(preset['binaryDir'])
        self.assertEqual(len(directories), 96)

    def test_save_preserves_other_presets_and_refuses_collision(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'CMakeUserPresets.json'
            original = {'version': 3, 'configurePresets': [{'name': 'other', 'generator': 'Ninja'}]}
            wizard.save_presets(path, original, wizard.defaults())
            first = json.loads(path.read_text())
            wizard.save_presets(path, first, wizard.defaults())
            self.assertEqual(json.loads(path.read_text()), first)
            self.assertEqual(first['configurePresets'][0], original['configurePresets'][0])
            before = path.read_bytes()
            with self.assertRaises(ValueError):
                wizard.save_presets(path, {'version': 3, 'configurePresets': [{'name': wizard.PRESET}]}, wizard.defaults())
            self.assertEqual(path.read_bytes(), before)

    def test_plain_validation_and_back(self):
        values = wizard.defaults()
        with patch('builtins.input', side_effect=['9', '2', '1,2', 'b', '2', '2', '2', 'y']):
            self.assertTrue(wizard.plain_wizard(values))
        self.assertEqual(values, dict(backend=['ov'], targets=['reality'], build_type=['Debug'], install=['copy']))
        with patch('builtins.input', return_value='q'):
            self.assertFalse(wizard.plain_wizard(values))

    def test_cmake_accepts_generated_presets(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root / 'CMakeLists.txt').write_text('cmake_minimum_required(VERSION 3.22)\nproject(check NONE)\n')
            wizard.save_presets(root / 'CMakeUserPresets.json', {'version': 3}, wizard.defaults())
            result = subprocess.run(['cmake', '--list-presets=all'], cwd=root, capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn(wizard.PRESET, result.stdout)


if __name__ == '__main__':
    unittest.main()
