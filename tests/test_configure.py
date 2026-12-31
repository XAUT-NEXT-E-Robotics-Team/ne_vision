import importlib.util
import itertools
import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location("wizard", Path(__file__).resolve().parents[1] / "configure.py")
wizard = importlib.util.module_from_spec(spec)
spec.loader.exec_module(wizard)


class WizardTests(unittest.TestCase):
    def test_all_combinations(self):
        directories = set()
        for backend, targets, kind, mode in itertools.product(
                ["default", "ov", "trt"], [["simulation"], ["reality"], ["simulation", "reality"]],
                ["Release", "Debug", "RelWithDebInfo", "MinSizeRel"], ["symlink", "copy"]):
            values = dict(backend=[backend], targets=targets, build_type=[kind], install=[mode])
            preset, _ = wizard.make_presets(values)
            cache = preset["cacheVariables"]
            self.assertEqual(cache["ADAPTER_ENABLE_NE_VISION_GD"], "ON" if "simulation" in targets else "OFF")
            for flag in ["ADAPTER_ENABLE_NE_VISION_REALITY", "DRIVER_ENABLE_NE_SERIAL_DRIVER", "DRIVER_ENABLE_NE_HIK_DRIVER"]:
                self.assertEqual(cache[flag], "ON" if "reality" in targets else "OFF")
            self.assertEqual(cache["CMAKE_BUILD_TYPE"], kind)
            self.assertEqual(cache["USE_SYMLINK_INSTALL"], "ON" if mode == "symlink" else "OFF")
            directories.add(preset["binaryDir"])
        self.assertEqual(len(directories), 72)

    def test_ros2_targets(self):
        for targets in (["ros2"], ["simulation", "ros2"], ["reality", "ros2"],
                        ["reality", "simulation", "ros2"]):
            preset, _ = wizard.make_presets(wizard.defaults({"targets": targets}))
            cache = preset["cacheVariables"]
            self.assertEqual(cache["DRIVER_ENABLE_NE_SERIAL_DRIVER"], "ON")
            self.assertEqual(cache["DRIVER_ENABLE_NE_HIK_DRIVER"], "ON")
            self.assertEqual(cache["CMAKE_INSTALL_PREFIX"], "${sourceDir}/install")
            self.assertEqual(cache["ADAPTER_ENABLE_NE_VISION_REALITY"], "ON" if "reality" in targets else "OFF")
            self.assertEqual(preset["vendor"][wizard.OWNER]["selections"]["targets"], targets)

    def test_configure_after_confirmation(self):
        for flags in ([], ["--apply"], ["--no-configure"]):
            with tempfile.TemporaryDirectory() as root, patch.object(wizard, "ROOT", Path(root)), \
                    patch("sys.argv", ["configure.py", "--plain", *flags]), \
                    patch("builtins.input", side_effect=["2", "3", "1", "1", "1", "y"]), \
                    patch("subprocess.run", return_value=subprocess.CompletedProcess([], 0)) as run:
                self.assertEqual(wizard.main(), 0)
                if "--no-configure" in flags:
                    run.assert_not_called()
                else:
                    run.assert_called_once_with(["cmake", "--preset", wizard.PRESET], cwd=Path(root))

    def test_build_and_install_non_ros2(self):
        with tempfile.TemporaryDirectory() as root:
            root_path = Path(root)
            values = wizard.defaults({"backend": ["ov"], "targets": ["reality"], "build_type": ["Release"], "install": ["symlink"]})
            wizard.save_presets(root_path / "CMakeUserPresets.json", {"version": 3}, values)
            preset, _ = wizard.make_presets(values)
            binary_dir = Path(preset["binaryDir"].replace("${sourceDir}", str(root_path)))

            with patch.object(wizard, "ROOT", root_path), \
                    patch("sys.argv", ["configure.py", "build", "-j", "4"]), \
                    patch("subprocess.run", return_value=subprocess.CompletedProcess([], 0)) as run:
                self.assertEqual(wizard.main(), 0)
                self.assertEqual(
                    [c.args[0] for c in run.call_args_list],
                    [
                        ["cmake", "--preset", wizard.PRESET],
                        ["cmake", "--build", "--preset", wizard.PRESET, "--parallel", "4"],
                    ],
                )

            binary_dir.mkdir(parents=True, exist_ok=True)
            (binary_dir / "CMakeCache.txt").write_text("# cache\n")
            with patch.object(wizard, "ROOT", root_path), \
                    patch("sys.argv", ["configure.py", "install"]), \
                    patch("subprocess.run", return_value=subprocess.CompletedProcess([], 0)) as run:
                self.assertEqual(wizard.main(), 0)
                run.assert_called_once_with(["cmake", "--install", str(binary_dir)], cwd=root_path)

    def test_build_and_install_ros2(self):
        with tempfile.TemporaryDirectory() as root:
            root_path = Path(root)
            values = wizard.defaults({"backend": ["ov"], "targets": ["ros2"], "build_type": ["RelWithDebInfo"], "install": ["symlink"]})
            wizard.save_presets(root_path / "CMakeUserPresets.json", {"version": 3}, values)
            cfg = wizard.load_saved_preset(root_path / "CMakeUserPresets.json")
            profile = cfg["binary_dir"].name
            binary_dir = root_path / "build" / "configured" / profile
            install_dir = root_path / "install"
            binary_dir.mkdir(parents=True, exist_ok=True)
            (binary_dir / "CMakeCache.txt").write_text("# cache\n")

            with patch.object(wizard, "ROOT", root_path), \
                    patch("sys.argv", ["configure.py", "build", "-j", "6"]), \
                    patch.object(wizard, "run_ros2_colcon", return_value=0) as colcon_run, \
                    patch("subprocess.run", return_value=subprocess.CompletedProcess([], 0)) as run:
                self.assertEqual(wizard.main(), 0)
                self.assertEqual(
                    [c.args[0] for c in run.call_args_list],
                    [
                        ["cmake", "--build", "--preset", wizard.PRESET, "--parallel", "6"],
                        ["cmake", "--install", str(binary_dir)],
                    ],
                )
                colcon_run.assert_called_once_with(
                    binary_dir, install_dir, "RelWithDebInfo", "symlink", jobs=6, reconfigure=False
                )

            with patch.object(wizard, "ROOT", root_path), \
                    patch("sys.argv", ["configure.py", "install", "-j", "6"]), \
                    patch.object(wizard, "run_ros2_colcon", return_value=0) as colcon_run, \
                    patch("subprocess.run", return_value=subprocess.CompletedProcess([], 0)) as run:
                self.assertEqual(wizard.main(), 0)
                run.assert_called_once_with(["cmake", "--install", str(binary_dir)], cwd=root_path)
                colcon_run.assert_called_once_with(binary_dir, install_dir, "RelWithDebInfo", "symlink", jobs=6)

    def test_ros2_colcon_uses_saved_build_type_and_install_mode(self):
        for build_type, mode in itertools.product(("Release", "Debug"), ("symlink", "copy")):
            with self.subTest(build_type=build_type, mode=mode), \
                    patch.object(Path, "exists", return_value=True), \
                    patch("subprocess.run", return_value=subprocess.CompletedProcess([], 0)) as run:
                wizard.run_ros2_colcon(Path("/build"), Path("/install"), build_type, mode)
                command = run.call_args.args[0][2]
                self.assertIn(f"-DCMAKE_BUILD_TYPE={build_type}", command)
                self.assertEqual("--symlink-install" in command, mode == "symlink")

    def test_build_missing_preset_returns_error(self):
        with tempfile.TemporaryDirectory() as root, patch.object(wizard, "ROOT", Path(root)), \
                patch("sys.argv", ["configure.py", "build"]):
            self.assertEqual(wizard.main(), 1)

    def test_save_preserves_other_presets_and_refuses_collision(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "CMakeUserPresets.json"
            original = {"version": 3, "configurePresets": [{"name": "other", "generator": "Ninja"}]}
            wizard.save_presets(path, original, wizard.defaults())
            first = json.loads(path.read_text())
            wizard.save_presets(path, first, wizard.defaults())
            self.assertEqual(json.loads(path.read_text()), first)
            self.assertEqual(first["configurePresets"][0], original["configurePresets"][0])
            before = path.read_bytes()
            with self.assertRaises(ValueError):
                wizard.save_presets(path, {"version": 3, "configurePresets": [{"name": wizard.PRESET}]}, wizard.defaults())
            self.assertEqual(path.read_bytes(), before)

    def test_plain_validation_and_back(self):
        values = wizard.defaults()
        with patch("builtins.input", side_effect=["9", "2", "1,2", "b", "2", "2", "2", "1", "y"]):
            self.assertTrue(wizard.plain_wizard(values))
        self.assertEqual(values, dict(backend=["ov"], targets=["reality"], build_type=["Debug"], install=["copy"], rerun=["no-rerun"]))
        with patch("builtins.input", return_value="q"):
            self.assertFalse(wizard.plain_wizard(values))

    def test_cmake_accepts_generated_presets(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root / "CMakeLists.txt").write_text("cmake_minimum_required(VERSION 3.22)\nproject(check NONE)\n")
            wizard.save_presets(root / "CMakeUserPresets.json", {"version": 3}, wizard.defaults())
            result = subprocess.run(["cmake", "--list-presets=all"], cwd=root, capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn(wizard.PRESET, result.stdout)


if __name__ == "__main__":
    unittest.main()

    def test_rerun_option(self):
        off_preset, _ = wizard.make_presets(wizard.defaults())
        self.assertEqual(off_preset["cacheVariables"]["NV_ENABLE_RERUN"], "OFF")
        on_preset, _ = wizard.make_presets(wizard.defaults({"rerun": ["rerun"]}))
        self.assertEqual(on_preset["cacheVariables"]["NV_ENABLE_RERUN"], "ON")
        self.assertNotEqual(off_preset["binaryDir"], on_preset["binaryDir"])
