import json
import os
import shlex
from pathlib import Path

from .daemon_config import ROOT, resolve

try:
    import psutil
except ImportError:
    psutil = None


def _ros_setup():
    """查找本机 ROS 2 setup.bash；无 ROS 2 环境返回 None。"""
    ros_root = Path("/opt/ros")
    if not ros_root.is_dir():
        return None
    preferred = os.environ.get("ROS_DISTRO", "jazzy")
    cand = ros_root / preferred / "setup.bash"
    if cand.is_file():
        return cand
    for child in sorted(ros_root.iterdir()):
        setup = child / "setup.bash"
        if setup.is_file():
            return setup
    return None


def _active_preset_prefix(root: Path):
    """读取 CMakeUserPresets.json 中当前配置的安装前缀（若存在）。"""
    presets_file = root / "CMakeUserPresets.json"
    if not presets_file.is_file():
        return None
    try:
        data = json.loads(presets_file.read_text(encoding="utf-8"))
        for p in data.get("configurePresets", []):
            if p.get("name") == "local-configured":
                val = p.get("cacheVariables", {}).get("CMAKE_INSTALL_PREFIX", "")
                if val:
                    val = val.replace("${sourceDir}", str(root))
                    return Path(val).resolve()
    except Exception:
        return None
    return None


def _install_prefixes(root: Path):
    """按优先级返回所有候选 install 前缀（当前 preset 优先，其次其他 configured，最后根 install/）。"""
    prefixes = []
    seen = set()

    def add(p: Path, tag: str):
        rp = p.resolve()
        if rp.is_dir() and rp not in seen:
            seen.add(rp)
            prefixes.append((rp, tag))

    active = _active_preset_prefix(root)
    if active is not None:
        add(active, active.name)

    configured = root / "install/configured"
    if configured.is_dir():
        for child in sorted(configured.iterdir()):
            if child.is_dir():
                add(child, child.name)

    legacy = root / "install"
    if legacy.is_dir():
        add(legacy, "install")

    return prefixes


def _is_exec(p: Path) -> bool:
    return p.is_file() and os.access(p, os.X_OK)


def discover_artifacts(root: Path, cfg: dict, paths: dict):
    """根据当前编译安装产物自动发现可启动的自瞄目标（无 ROS 2 时仅发现非 ROS 产物）。"""
    artifacts = []
    adapter_cfg = cfg.get("adapter", {})
    cfg_exe_raw = str(adapter_cfg.get("executable", "") or "")
    cfg_args = list(adapter_cfg.get("args", []) or [])

    # 1. 若 daemon.yaml 显式配置了非默认可执行文件（如单测脚本或自定义宿主），优先纳入
    default_reality = "install/bin/ne_vision_reality"
    if cfg_exe_raw and cfg_exe_raw != default_reality:
        exe = resolve(cfg_exe_raw)
        if _is_exec(exe):
            artifacts.append(
                dict(
                    id="configured",
                    label=str(adapter_cfg.get("name") or exe.name),
                    kind="custom",
                    uses_serial=False,
                    command=[str(exe), *cfg_args],
                    env=dict(
                        NV_CONFIG_PATH=str(paths["config"]),
                        NV_HARDWARE_PATH=str(paths["hardware"]),
                    ),
                    config_path=str(paths["config"]),
                )
            )

    prefixes = _install_prefixes(root)
    ros_setup = _ros_setup()

    per_prefix = []
    reality_count = 0
    ros2_count = 0

    for prefix, tag in prefixes:
        # 实车单体产物（无 ROS 2 依赖，含串口）
        real_bin = prefix / "bin/ne_vision_reality"
        if _is_exec(real_bin):
            cfg_p = prefix / "share/ne_vision_reality/config/config.yaml"
            hw_p = prefix / "share/ne_vision_reality/config/hardware.yaml"
            if not cfg_p.is_file():
                cfg_p = paths["config"]
            if not hw_p.is_file():
                hw_p = paths["hardware"]
            per_prefix.append(("reality", prefix, tag, real_bin, cfg_p, hw_p))
            reality_count += 1

        # ROS 2 视觉产物（仅 ne_vision_ros2，绝对不启动 ne_serial_ros2）
        if ros_setup is not None:
            ros2_bin = prefix / "lib/ne_vision_ros2/ne_vision_ros2_node"
            ros2_launch = prefix / "share/ne_vision_bringup/launch/vision_ros2.launch.py"
            ros2_cfg = prefix / "share/ne_vision_bringup/config/vision_ros2.yaml"
            local_setup = prefix / "local_setup.bash"
            if not local_setup.is_file():
                local_setup = prefix / "setup.bash"
            if _is_exec(ros2_bin) and ros2_launch.is_file() and local_setup.is_file():
                per_prefix.append(("ros2", prefix, tag, local_setup, ros2_cfg, None))
                ros2_count += 1

    multi_real = reality_count > 1
    multi_ros2 = ros2_count > 1
    for kind, prefix, tag, a1, a2, a3 in per_prefix:
        if kind == "reality":
            aid = f"reality:{tag}" if multi_real else "reality"
            label = (
                f"ne_vision_reality ({tag})" if multi_real else "ne_vision_reality"
            )
            artifacts.append(
                dict(
                    id=aid,
                    label=label,
                    kind="reality",
                    uses_serial=True,
                    command=[
                        str(a1),
                        *(cfg_args if cfg_exe_raw == default_reality else []),
                    ],
                    env=dict(
                        NV_CONFIG_PATH=str(a2),
                        NV_HARDWARE_PATH=str(a3),
                    ),
                    config_path=str(a2),
                )
            )
        else:
            aid = f"ros2:{tag}" if multi_ros2 else "ros2"
            label = f"ne_vision_ros2 ({tag})" if multi_ros2 else "ne_vision_ros2"
            launch_cmd = (
                f"source {shlex.quote(str(ros_setup))} && "
                f"source {shlex.quote(str(a1))} && "
                f"exec ros2 launch ne_vision_bringup vision_ros2.launch.py"
            )
            if a2.is_file():
                launch_cmd += f" vision_params_file:={shlex.quote(str(a2))}"
            artifacts.append(
                dict(
                    id=aid,
                    label=label,
                    kind="ros2",
                    uses_serial=False,
                    command=["/bin/bash", "-c", launch_cmd],
                    env={},
                    config_path=str(a2) if a2.is_file() else "",
                )
            )

    return artifacts


def _iter_cmdlines():
    """纯 OS 进程命令行枚举（不依赖 ROS 2）。"""
    if psutil is not None:
        for proc in psutil.process_iter(["pid", "cmdline"]):
            try:
                cmd = proc.info.get("cmdline") or []
                if cmd:
                    yield proc.info["pid"], " ".join(cmd)
            except (psutil.NoSuchProcess, psutil.AccessDenied, psutil.ZombieProcess):
                continue
        return
    proc_dir = Path("/proc")
    if not proc_dir.is_dir():
        return
    for entry in proc_dir.iterdir():
        if not entry.name.isdigit():
            continue
        try:
            raw = (entry / "cmdline").read_bytes()
            if raw:
                yield int(entry.name), raw.replace(b"\x00", b" ").decode(errors="ignore")
        except OSError:
            continue


def detect_nav_serial() -> bool:
    """检测导航串口节点（ne_serial_ros2 / serial_ros2.launch.py）是否正在运行。"""
    my_pid = os.getpid()
    for pid, cmd in _iter_cmdlines():
        if pid == my_pid:
            continue
        if (
            "ne_serial_ros2_node" in cmd
            or "serial_ros2.launch.py" in cmd
            or ("ne_vision_bringup" in cmd and "bringup.launch.py" in cmd)
        ):
            return True
    return False
