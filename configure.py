#!/usr/bin/env python3
"""English build wizard and unified build/install runner. Requires only Python 3's standard library."""
import argparse
import copy
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parent
PRESET = "local-configured"
OWNER = "ne-vision-build-wizard"
ROS2_BASE_PATH = "adapters/ros2"

# Add choices or steps here; UI, persistence and CMake mapping share this schema.
STEPS = [
    {"key": "backend", "title": "Detector backend", "multi": False,
     "choices": [
         ("default", "Default (no detection)", {"NE_VISION_DETECTOR_BACKEND": "ne_detector_default"}),
         ("ov", "OpenVINO (requires OpenVINO Runtime)", {"NE_VISION_DETECTOR_BACKEND": "ne_detector_adl_ov"}),
         ("trt", "TensorRT / NVIDIA (requires CUDA and TensorRT)", {"NE_VISION_DETECTOR_BACKEND": "ne_detector_adl_trt"})],
     "default": ["default"]},
    {"key": "targets", "title": "Build targets (select one or more)", "multi": True,
     "choices": [
         ("simulation", "Simulation (Godot)", {"ADAPTER_ENABLE_NE_VISION_GD": "ON"}),
         ("reality", "Real vehicle (serial + Hikvision; requires MVS SDK)", {
             "ADAPTER_ENABLE_NE_VISION_REALITY": "ON", "DRIVER_ENABLE_NE_SERIAL_DRIVER": "ON",
             "DRIVER_ENABLE_NE_HIK_DRIVER": "ON"}),
         ("ros2", "ROS 2 (serial + Hikvision; requires MVS SDK and ROS 2 Jazzy)", {
             "DRIVER_ENABLE_NE_SERIAL_DRIVER": "ON", "DRIVER_ENABLE_NE_HIK_DRIVER": "ON"})], "default": ["simulation"]},
    {"key": "build_type", "title": "Build type", "multi": False,
     "choices": [(v, v, {"CMAKE_BUILD_TYPE": v}) for v in ("Release", "Debug", "RelWithDebInfo", "MinSizeRel")],
     "default": ["Release"]},
    {"key": "install", "title": "Installation mode", "multi": False,
     "choices": [("symlink", "Symlink (resources stay linked to the source tree)", {"USE_SYMLINK_INSTALL": "ON"}),
                 ("copy", "Copy (independent resource files)", {"USE_SYMLINK_INSTALL": "OFF"})],
     "default": ["symlink"]},
    {"key": "rerun", "title": "Rerun debug backend (requires network download on first build)", "multi": False,
     "choices": [
         ("no-rerun", "Disabled (offline build, Web debugger only)", {"NV_ENABLE_RERUN": "OFF"}),
         ("rerun", "Enabled (downloads Rerun C++ SDK)", {"NV_ENABLE_RERUN": "ON"})],
     "default": ["no-rerun"]},
]


def defaults(saved=None):
    saved = saved or {}
    result = {}
    for step in STEPS:
        values = saved.get(step["key"], step["default"])
        allowed = {c[0] for c in step["choices"]}
        if (not isinstance(values, list) or not values
                or any(not isinstance(v, str) or v not in allowed for v in values)
                or (not step["multi"] and len(values) != 1)):
            values = step["default"]
        result[step["key"]] = list(dict.fromkeys(values))
    return result


def plain_wizard(values, action="save & configure"):
    print("NE Vision Build Configuration\nEnter numbers; use commas for multiple choices. Enter keeps the selection.\nType b to go back or q to cancel.")
    index = 0
    while index < len(STEPS):
        step = STEPS[index]
        selected = values[step["key"]]
        print(f"\nStep {index + 1}/{len(STEPS)}: {step['title']}")
        for n, (key, label, _) in enumerate(step["choices"], 1):
            print(f"  {n}. [{'x' if key in selected else ' '}] {label}")
        answer = input("Selection: ").strip().lower()
        if answer == "q":
            return False
        if answer == "b":
            index = max(0, index - 1)
            continue
        if answer:
            try:
                numbers = list(dict.fromkeys(int(v) for v in answer.replace(",", " ").split()))
                if (not numbers or any(n < 1 or n > len(step["choices"]) for n in numbers)
                        or (not step["multi"] and len(numbers) != 1)):
                    raise ValueError
                values[step["key"]] = [step["choices"][n - 1][0] for n in numbers]
            except ValueError:
                print("Invalid selection. Choose the listed number(s).")
                continue
        index += 1
    print_summary(values)
    return input(f"Enter: {action} [Y/n]: ").strip().lower() in ("", "y", "yes")


def terminal_wizard(screen, values, action):
    import curses
    try:
        curses.curs_set(0)
    except curses.error:
        pass
    screen.keypad(True)
    index, error = 0, ""
    cursor = next(i for i, c in enumerate(STEPS[0]["choices"]) if c[0] in values[STEPS[0]["key"]])
    while True:
        screen.erase()
        height, width = screen.getmaxyx()
        def line(y, text, highlight=False):
            if y < height - 1:
                screen.addnstr(y, 1, text, max(0, width - 2), curses.A_REVERSE if highlight else 0)
        line(1, "NE Vision Build Configuration")
        if index == len(STEPS):
            line(3, "Review configuration")
            for n, step in enumerate(STEPS):
                line(5 + n, f"{step['key']}: {', '.join(values[step['key']])}")
            line(11, f"Enter: {action}   Left / b: back   q / Esc: cancel")
        else:
            step = STEPS[index]
            line(3, f"Step {index + 1}/{len(STEPS)}: {step['title']}")
            for n, (key, label, _) in enumerate(step["choices"]):
                mark = "x" if key in values[step["key"]] else " "
                line(5 + n, f"[{mark}] {label}", n == cursor)
            line(11, "Up/Down: move   Space: select   Enter: next   Left / b: back   q: cancel")
            line(13, error)
        if height < 16 or width < 60:
            line(0, "Terminal too small; resize to at least 60 x 16 or use --plain.")
        screen.refresh()
        key = screen.getch()
        error = ""
        if key in (ord("q"), 27):
            return False
        if key in (ord("b"), curses.KEY_LEFT):
            index = max(0, index - 1)
            previous = STEPS[index]
            cursor = next((i for i, c in enumerate(previous["choices"]) if c[0] in values[previous["key"]]), 0)
            continue
        if index == len(STEPS):
            if key in (10, 13, curses.KEY_ENTER):
                return True
            continue
        if key in (curses.KEY_UP, curses.KEY_DOWN):
            cursor = (cursor + (1 if key == curses.KEY_DOWN else -1)) % len(step["choices"])
        elif key == ord(" "):
            selected = values[step["key"]]
            item = step["choices"][cursor][0]
            if step["multi"]:
                selected.remove(item) if item in selected else selected.append(item)
            else:
                values[step["key"]] = [item]
        elif key in (10, 13, curses.KEY_ENTER):
            if not step["multi"]:
                values[step["key"]] = [step["choices"][cursor][0]]
            if not values[step["key"]]:
                error = "Select at least one target."
                continue
            index += 1
            if index < len(STEPS):
                next_step = STEPS[index]
                cursor = next(i for i, c in enumerate(next_step["choices"]) if c[0] in values[next_step["key"]])


def print_summary(values):
    print("\nConfiguration:")
    for step in STEPS:
        print(f"  {step['key']}: {', '.join(values[step['key']])}")


def make_presets(values):
    values = defaults(values)
    cache = {"CMAKE_C_COMPILER": "clang", "CMAKE_CXX_COMPILER": "clang++",
             "CMAKE_EXPORT_COMPILE_COMMANDS": "ON", "CMAKE_POSITION_INDEPENDENT_CODE": "ON",
             "MVS_SDK_ROOT": "/opt/MVS"}
    # Explicitly reset every target flag so deselecting a target actually disables it.
    for step in STEPS:
        if step["multi"]:
            for _, _, variables in step["choices"]:
                cache.update({k: "OFF" for k in variables})
        for key, _, variables in step["choices"]:
            if key in values[step["key"]]:
                cache.update(variables)
    profile = "-".join("+".join(sorted(values[s["key"]])) for s in STEPS)
    # Always install directly into install/ so external launchers share one stable prefix.
    cache["CMAKE_INSTALL_PREFIX"] = "${sourceDir}/install"
    configure = {"name": PRESET, "displayName": "Local wizard configuration", "generator": "Ninja",
                 "binaryDir": "${sourceDir}/build/configured/" + profile, "cacheVariables": cache,
                 "vendor": {OWNER: {"selections": values}}}
    build = {"name": PRESET, "configurePreset": PRESET, "vendor": {OWNER: {}}}
    return configure, build


def save_presets(path, document, values):
    result = copy.deepcopy(document)
    result["version"] = max(3, result.get("version", 3))
    for section, preset in zip(("configurePresets", "buildPresets"), make_presets(values)):
        entries = result.setdefault(section, [])
        old = next((p for p in entries if p["name"] == PRESET), None)
        if old is not None and OWNER not in old.get("vendor", {}):
            raise ValueError(f"Preset '{PRESET}' already exists and is not owned by this tool.")
        entries[:] = [p for p in entries if p["name"] != PRESET] + [preset]
    write_json_atomically(path, result)


def write_json_atomically(path, document):
    # Replace only after the complete file has been written successfully.
    name = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", dir=path.parent, delete=False) as stream:
            name = stream.name
            json.dump(document, stream, indent=2)
            stream.write("\n")
        os.replace(name, path)
    finally:
        if name and os.path.exists(name):
            os.unlink(name)


def load_user_presets(path):
    document = json.loads(path.read_text()) if path.exists() else {"version": 3}
    if not isinstance(document, dict) or not isinstance(document.get("version"), int):
        raise ValueError("Invalid CMakeUserPresets.json: expected a preset object with a version.")
    for section in ("configurePresets", "buildPresets"):
        if not isinstance(document.get(section, []), list) or any(
                not isinstance(p, dict) or not isinstance(p.get("name"), str)
                for p in document.get(section, [])):
            raise ValueError(f"Invalid preset section: {section}")
    return document


def load_saved_preset(path):
    if not path.exists():
        raise ValueError("No local configuration found. Run './configure.py' first.")
    document = load_user_presets(path)
    preset = next((p for p in document.get("configurePresets", []) if p["name"] == PRESET), None)
    if preset is None:
        raise ValueError(f"Preset '{PRESET}' not found in {path}. Run './configure.py' first.")
    vendor = preset.get("vendor", {}).get(OWNER)
    if not isinstance(vendor, dict):
        raise ValueError(f"Preset '{PRESET}' is not owned by {OWNER}.")
    values = defaults(vendor.get("selections", {}))
    cache = preset.get("cacheVariables", {})
    if cache.get("CMAKE_INSTALL_PREFIX", "").startswith("${sourceDir}/install/configured/"):
        # 将旧版 install/configured/<profile> preset 迁移回统一的 install/ 目录。
        save_presets(path, document, values)
        preset, _ = make_presets(values)
        cache = preset["cacheVariables"]
    binary_dir = Path(preset["binaryDir"].replace("${sourceDir}", str(ROOT)))
    install_dir = Path(cache.get("CMAKE_INSTALL_PREFIX", "${sourceDir}/install").replace("${sourceDir}", str(ROOT)))
    build_type = cache.get("CMAKE_BUILD_TYPE", "Release")
    return {"values": values, "binary_dir": binary_dir, "install_dir": install_dir, "build_type": build_type}


def publish_compile_commands(cfg):
    binary_dir = cfg["binary_dir"]
    core_database = binary_dir / "compile_commands.json"
    if not core_database.is_file():
        return

    destination = ROOT / "build" / "clangd" / "compile_commands.json"
    try:
        commands = json.loads(core_database.read_text())
        ros2_database = binary_dir / "ros2" / "compile_commands.json"
        if "ros2" in cfg["values"]["targets"] and ros2_database.is_file():
            commands.extend(json.loads(ros2_database.read_text()))
        destination.parent.mkdir(parents=True, exist_ok=True)
        write_json_atomically(destination, commands)
    except (OSError, ValueError) as exc:
        print(f"Warning: could not update the clangd compilation database: {exc}", file=sys.stderr)


def run_step(cmd, **kwargs):
    label = cmd if isinstance(cmd, str) else " ".join(shlex.quote(str(c)) for c in cmd)
    print(f"+ {label}", flush=True)
    return subprocess.run(cmd, cwd=ROOT, **kwargs).returncode


def ros2_install_prefix_mismatch(ros2_build_dir, install_dir):
    if not ros2_build_dir.is_dir():
        return False
    expected = str(install_dir)
    for cache_file in ros2_build_dir.glob("*/CMakeCache.txt"):
        for line in cache_file.read_text(errors="ignore").splitlines():
            if line.startswith("CMAKE_INSTALL_PREFIX:"):
                if line.split("=", 1)[1].strip() != expected:
                    return True
                break
    return False


def run_ros2_colcon(binary_dir, install_dir, build_type, install_mode, jobs=None, reconfigure=False):
    # 使用 ROS 2 环境并以 --merge-install 合并安装到目标 install 目录。
    ros_distro = os.environ.get("ROS_DISTRO", "jazzy")
    ros_setup = Path(f"/opt/ros/{ros_distro}/setup.bash")
    if not ros_setup.exists():
        raise ValueError(f"ROS 2 setup script not found: {ros_setup}")
    ros2_build_dir = binary_dir / "ros2"
    colcon_cmd = [
        "colcon", "build", "--merge-install",
        "--build-base", str(ros2_build_dir),
        "--install-base", str(install_dir),
        "--base-paths", ROS2_BASE_PATH,
    ]
    if install_mode == "symlink":
        colcon_cmd.append("--symlink-install")
    if reconfigure or ros2_install_prefix_mismatch(ros2_build_dir, install_dir):
        colcon_cmd.append("--cmake-force-configure")
    if jobs is not None:
        colcon_cmd.extend(["--parallel-workers", str(jobs)])
    colcon_cmd.extend([
        "--cmake-args",
        f"-DCMAKE_BUILD_TYPE={build_type}",
        f"-DCMAKE_INSTALL_PREFIX={install_dir}",
        "-DCMAKE_EXPORT_COMPILE_COMMANDS=ON",
    ])
    env = os.environ.copy()
    if jobs is not None:
        env["CMAKE_BUILD_PARALLEL_LEVEL"] = str(jobs)
    prefix = str(install_dir)
    shell_cmd = (
        f"source {shlex.quote(str(ros_setup))} && "
        f"export CMAKE_PREFIX_PATH={shlex.quote(prefix)}${{CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}} && "
        f"{' '.join(shlex.quote(c) for c in colcon_cmd)}"
    )
    print(f"+ {' '.join(shlex.quote(c) for c in colcon_cmd)}", flush=True)
    return subprocess.run(["/bin/bash", "-c", shell_cmd], cwd=ROOT, env=env).returncode


def run_build(path, jobs=None, reconfigure=False):
    cfg = load_saved_preset(path)
    values = cfg["values"]
    binary_dir = cfg["binary_dir"]
    install_dir = cfg["install_dir"]
    print_summary(values)
    if reconfigure or not (binary_dir / "CMakeCache.txt").exists():
        rc = run_step(["cmake", "--preset", PRESET])
        if rc:
            return rc
        publish_compile_commands(cfg)
    build_cmd = ["cmake", "--build", "--preset", PRESET]
    if jobs is not None:
        build_cmd.extend(["--parallel", str(jobs)])
    rc = run_step(build_cmd)
    publish_compile_commands(cfg)
    if rc:
        return rc
    if "ros2" in values["targets"]:
        # ROS 2 适配器依赖导出的 ne_visionConfig.cmake，因此先安装核心库再编译 ROS 2 包。
        rc = run_step(["cmake", "--install", str(binary_dir)])
        if rc:
            return rc
        rc = run_ros2_colcon(
            binary_dir, install_dir, cfg["build_type"], values["install"][0], jobs=jobs, reconfigure=reconfigure
        )
        if rc:
            return rc
        publish_compile_commands(cfg)
        print(f"\nBuild complete (including ROS 2 merged into {install_dir}).")
        print(f"Load environment with:\n  source {shlex.quote(str(install_dir / 'setup.zsh'))}  # zsh")
        print(f"  source {shlex.quote(str(install_dir / 'setup.bash'))}  # Bash")
    else:
        print("\nBuild complete. Install with:\n  ./configure.py install")
    return 0


def run_install(path, jobs=None):
    cfg = load_saved_preset(path)
    values = cfg["values"]
    binary_dir = cfg["binary_dir"]
    install_dir = cfg["install_dir"]
    if not (binary_dir / "CMakeCache.txt").exists():
        raise ValueError(f"Build directory '{binary_dir}' is not configured yet. Run './configure.py build' first.")
    print_summary(values)
    rc = run_step(["cmake", "--install", str(binary_dir)])
    if rc:
        return rc
    if "ros2" in values["targets"]:
        rc = run_ros2_colcon(binary_dir, install_dir, cfg["build_type"], values["install"][0], jobs=jobs)
        if rc:
            return rc
        publish_compile_commands(cfg)
        print(f"\nInstall complete: {install_dir}")
        print(f"Load environment with:\n  source {shlex.quote(str(install_dir / 'setup.zsh'))}  # zsh")
        print(f"  source {shlex.quote(str(install_dir / 'setup.bash'))}  # Bash")
    else:
        print(f"\nInstall complete: {install_dir}")
    return 0


def positive_int(value):
    parsed = int(value)
    if parsed < 1:
        raise argparse.ArgumentTypeError("must be >= 1")
    return parsed


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plain", action="store_true", help="use numbered prompts instead of a full-screen menu")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--apply", action="store_true", help="configure after saving (default, kept for compatibility)")
    mode.add_argument("--no-configure", action="store_true", help="only save the local preset")

    subparsers = parser.add_subparsers(dest="command")
    build_p = subparsers.add_parser("build", help="build targets according to the saved local configuration")
    build_p.add_argument("-j", "--jobs", type=positive_int, default=None, help="parallel build job count")
    build_p.add_argument("--reconfigure", action="store_true", help="re-run cmake configure before building")

    install_p = subparsers.add_parser("install", help="install targets according to the saved local configuration")
    install_p.add_argument("-j", "--jobs", type=positive_int, default=None, help="parallel worker count for ROS 2 install")
    return parser


def main():
    parser = build_parser()
    args = parser.parse_args()
    path = ROOT / "CMakeUserPresets.json"
    try:
        if args.command in ("build", "install"):
            if args.plain or args.apply or args.no_configure:
                parser.error(f"Wizard flags (--plain/--apply/--no-configure) cannot be used with '{args.command}'.")
            if args.command == "build":
                return run_build(path, jobs=args.jobs, reconfigure=args.reconfigure)
            return run_install(path, jobs=args.jobs)

        document = load_user_presets(path)
        saved = next((p.get("vendor", {}).get(OWNER, {}).get("selections", {})
                      for p in document.get("configurePresets", []) if p["name"] == PRESET), {})
        values = defaults(saved)
        action = "save only" if args.no_configure else "save & configure"
        if args.plain or not sys.stdin.isatty() or not sys.stdout.isatty() or os.environ.get("TERM") in (None, "dumb"):
            accepted = plain_wizard(values, action)
        else:
            import curses
            accepted = curses.wrapper(terminal_wizard, values, action)
        if not accepted:
            print("Cancelled. No files changed.")
            return 0
        save_presets(path, document, values)
        print_summary(values)
        print(f"\nSaved {path}")
        if not args.no_configure:
            rc = run_step(["cmake", "--preset", PRESET])
            if rc:
                return rc
            publish_compile_commands(load_saved_preset(path))
        print("\nNext steps from the project root:")
        print("  ./configure.py build")
        print("  ./configure.py install")
        return 0
    except (KeyboardInterrupt, EOFError):
        print("\nCancelled.")
        return 130
    except (OSError, ValueError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
