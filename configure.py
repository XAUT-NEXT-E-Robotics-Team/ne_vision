#!/usr/bin/env python3
"""English build wizard. Requires only Python 3's standard library."""
import argparse
import copy
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parent
PRESET = "local-configured"
OWNER = "ne-vision-build-wizard"

# Add choices or steps here; UI, persistence and CMake mapping share this schema.
STEPS = [
    {"key": "backend", "title": "Detector backend", "multi": False,
     "choices": [
         ("default", "Default (no detection)", {"NE_VISION_DETECTOR_BACKEND": "ne_detector_default"}),
         ("ov", "OpenVINO (requires OpenVINO Runtime)", {"NE_VISION_DETECTOR_BACKEND": "ne_detector_adl_ov"}),
         ("trt", "TensorRT / NVIDIA (currently an interface skeleton)", {"NE_VISION_DETECTOR_BACKEND": "ne_detector_adl_trt"}),
         ("rknn", "RKNN / RK3576 NPU (requires librknnrt 2.3.0)", {"NE_VISION_DETECTOR_BACKEND": "ne_detector_adl_rknn", "RKNN_API_ROOT": "/usr"})],
     "default": ["default"]},
    {"key": "targets", "title": "Build targets (select one or both)", "multi": True,
     "choices": [
         ("simulation", "Simulation (Godot)", {"ADAPTER_ENABLE_NE_VISION_GD": "ON"}),
         ("reality", "Real vehicle (serial + Hikvision; requires MVS SDK)", {
             "ADAPTER_ENABLE_NE_VISION_REALITY": "ON", "DRIVER_ENABLE_NE_SERIAL_DRIVER": "ON",
             "DRIVER_ENABLE_NE_HIK_DRIVER": "ON"})], "default": ["simulation"]},
    {"key": "build_type", "title": "Build type", "multi": False,
     "choices": [(v, v, {"CMAKE_BUILD_TYPE": v}) for v in ("Release", "Debug", "RelWithDebInfo", "MinSizeRel")],
     "default": ["Release"]},
    {"key": "install", "title": "Resource installation (binaries are still installed normally)", "multi": False,
     "choices": [("symlink", "Symlink (resources stay linked to the source tree)", {"USE_SYMLINK_INSTALL": "ON"}),
                 ("copy", "Copy (independent resource files)", {"USE_SYMLINK_INSTALL": "OFF"})],
     "default": ["symlink"]},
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


def plain_wizard(values):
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
                numbers = list(dict.fromkeys(int(v) for v in answer.replace(',', ' ').split()))
                if (not numbers or any(n < 1 or n > len(step['choices']) for n in numbers)
                        or (not step['multi'] and len(numbers) != 1)):
                    raise ValueError
                values[step['key']] = [step['choices'][n - 1][0] for n in numbers]
            except ValueError:
                print("Invalid selection. Choose the listed number(s).")
                continue
        index += 1
    print_summary(values)
    return input("Save local CMake preset? [Y/n]: ").strip().lower() in ('', 'y', 'yes')


def terminal_wizard(screen, values):
    import curses
    try:
        curses.curs_set(0)
    except curses.error:
        pass
    screen.keypad(True)
    index, error = 0, ''
    cursor = next(i for i, c in enumerate(STEPS[0]['choices']) if c[0] in values[STEPS[0]['key']])
    while True:
        screen.erase()
        height, width = screen.getmaxyx()
        def line(y, text, highlight=False):
            if y < height - 1:
                screen.addnstr(y, 1, text, max(0, width - 2), curses.A_REVERSE if highlight else 0)
        line(1, 'NE Vision Build Configuration')
        if index == len(STEPS):
            line(3, 'Review configuration')
            for n, step in enumerate(STEPS):
                line(5 + n, f"{step['key']}: {', '.join(values[step['key']])}")
            line(11, 'Enter: save   Left / b: back   q / Esc: cancel')
        else:
            step = STEPS[index]
            line(3, f"Step {index + 1}/{len(STEPS)}: {step['title']}")
            for n, (key, label, _) in enumerate(step['choices']):
                mark = 'x' if key in values[step['key']] else ' '
                line(5 + n, f"[{mark}] {label}", n == cursor)
            line(11, 'Up/Down: move   Space: select   Enter: next   Left / b: back   q: cancel')
            line(13, error)
        if height < 16 or width < 60:
            line(0, 'Terminal too small; resize to at least 60 x 16 or use --plain.')
        screen.refresh()
        key = screen.getch()
        error = ''
        if key in (ord('q'), 27):
            return False
        if key in (ord('b'), curses.KEY_LEFT):
            index = max(0, index - 1)
            previous = STEPS[index]
            cursor = next((i for i, c in enumerate(previous['choices']) if c[0] in values[previous['key']]), 0)
            continue
        if index == len(STEPS):
            if key in (10, 13, curses.KEY_ENTER):
                return True
            continue
        if key in (curses.KEY_UP, curses.KEY_DOWN):
            cursor = (cursor + (1 if key == curses.KEY_DOWN else -1)) % len(step['choices'])
        elif key == ord(' '):
            selected = values[step['key']]
            item = step['choices'][cursor][0]
            if step['multi']:
                selected.remove(item) if item in selected else selected.append(item)
            else:
                values[step['key']] = [item]
        elif key in (10, 13, curses.KEY_ENTER):
            if not step['multi']:
                values[step['key']] = [step['choices'][cursor][0]]
            if not values[step['key']]:
                error = 'Select at least one target.'
                continue
            index += 1
            if index < len(STEPS):
                next_step = STEPS[index]
                cursor = next(i for i, c in enumerate(next_step['choices']) if c[0] in values[next_step['key']])


def print_summary(values):
    print('\nConfiguration:')
    for step in STEPS:
        print(f"  {step['key']}: {', '.join(values[step['key']])}")


def make_presets(values):
    cache = {"CMAKE_C_COMPILER": "clang", "CMAKE_CXX_COMPILER": "clang++",
             "CMAKE_EXPORT_COMPILE_COMMANDS": "ON", "CMAKE_POSITION_INDEPENDENT_CODE": "ON",
             "MVS_SDK_ROOT": "/opt/MVS"}
    # Explicitly reset every target flag so deselecting a target actually disables it.
    for step in STEPS:
        if step['multi']:
            for _, _, variables in step['choices']:
                cache.update({k: 'OFF' for k in variables})
        for key, _, variables in step['choices']:
            if key in values[step['key']]:
                cache.update(variables)
    profile = '-'.join('+'.join(sorted(values[s['key']])) for s in STEPS)
    # Separate configurations also prevent copy installs from reusing symlink destinations.
    cache['CMAKE_INSTALL_PREFIX'] = '${sourceDir}/install/configured/' + profile
    configure = {"name": PRESET, "displayName": "Local wizard configuration", "generator": "Ninja",
                 "binaryDir": '${sourceDir}/build/configured/' + profile, "cacheVariables": cache,
                 "vendor": {OWNER: {"selections": values}}}
    build = {"name": PRESET, "configurePreset": PRESET, "vendor": {OWNER: {}}}
    return configure, build


def save_presets(path, document, values):
    result = copy.deepcopy(document)
    result['version'] = max(3, result.get('version', 3))
    for section, preset in zip(('configurePresets', 'buildPresets'), make_presets(values)):
        entries = result.setdefault(section, [])
        old = next((p for p in entries if p['name'] == PRESET), None)
        if old is not None and OWNER not in old.get('vendor', {}):
            raise ValueError(f"Preset '{PRESET}' already exists and is not owned by this tool.")
        entries[:] = [p for p in entries if p['name'] != PRESET] + [preset]
    # Replace only after the complete file has been written successfully.
    name = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, delete=False) as stream:
            name = stream.name
            json.dump(result, stream, indent=2)
            stream.write('\n')
        os.replace(name, path)
    finally:
        if name and os.path.exists(name):
            os.unlink(name)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plain', action='store_true', help='use numbered prompts instead of a full-screen menu')
    parser.add_argument('--apply', action='store_true', help='run CMake configure after saving (does not build or install)')
    args = parser.parse_args()
    path = ROOT / 'CMakeUserPresets.json'
    try:
        document = json.loads(path.read_text()) if path.exists() else {'version': 3}
        if not isinstance(document, dict) or not isinstance(document.get('version'), int):
            raise ValueError('Invalid CMakeUserPresets.json: expected a preset object with a version.')
        for section in ('configurePresets', 'buildPresets'):
            if not isinstance(document.get(section, []), list) or any(
                    not isinstance(p, dict) or not isinstance(p.get('name'), str)
                    for p in document.get(section, [])):
                raise ValueError(f'Invalid preset section: {section}')
        saved = next((p.get('vendor', {}).get(OWNER, {}).get('selections', {})
                      for p in document.get('configurePresets', []) if p['name'] == PRESET), {})
        values = defaults(saved)
        if args.plain or not sys.stdin.isatty() or not sys.stdout.isatty() or os.environ.get('TERM') in (None, 'dumb'):
            accepted = plain_wizard(values)
        else:
            import curses
            accepted = curses.wrapper(terminal_wizard, values)
        if not accepted:
            print('Cancelled. No files changed.')
            return 0
        save_presets(path, document, values)
        print_summary(values)
        print(f'\nSaved {path}\n\nRun from the project root:\n  cmake --preset {PRESET}\n  cmake --build --preset {PRESET}')
        binary = make_presets(values)[0]['binaryDir'].replace('${sourceDir}/', '')
        print(f'  cmake --install {binary}')
        if args.apply:
            return subprocess.run(['cmake', '--preset', PRESET], cwd=ROOT).returncode
        return 0
    except (KeyboardInterrupt, EOFError):
        print('\nCancelled. No files changed.')
        return 130
    except (OSError, ValueError) as exc:
        print(f'Error: {exc}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
