import shutil
import subprocess
from pathlib import Path

try:
    import psutil
except ImportError:
    psutil = None
prev = {}


def proc():
    cores = []
    for line in Path("/proc/stat").read_text().splitlines():
        if not line.startswith("cpu"):
            break
        key, *fields = line.split()
        nums = list(map(int, fields[:8]))
        total = sum(nums)
        idle = sum(nums[3:5])
        a, b = prev.get(key, (0, 0))
        prev[key] = (total, idle)
        cores.append(round(100 * (1 - (idle - b) / max(1, total - a)), 1))
    m = {
        s.split(":")[0]: int(s.split()[1]) * 1024
        for s in Path("/proc/meminfo").read_text().splitlines()
    }
    return cores[0], cores[1:], m["MemTotal"], m["MemTotal"] - m["MemAvailable"]


def metrics(root):
    disk = shutil.disk_usage(root)
    if psutil:
        m = psutil.virtual_memory()
        cpu, cores, total, used = (
            psutil.cpu_percent(),
            psutil.cpu_percent(percpu=True),
            m.total,
            m.total - m.available,
        )
    else:
        cpu, cores, total, used = proc()
    temps = []
    for p in Path("/sys/class/thermal").glob("thermal_zone*/temp"):
        try:
            temps.append(float(p.read_text()) / 1000)
        except (ValueError, OSError):
            pass
    gpu = None
    try:
        load = (
            next(Path("/sys/devices/platform").glob("**/*gpu*/load"), None)
            if not prev.get("gpu_checked")
            else prev.get("load")
        )
        prev.update(gpu_checked=True, load=load)
        if load:
            gpu = float(load.read_text()) / 10
        elif shutil.which("nvidia-smi"):
            gpu = float(
                subprocess.check_output(
                    [
                        "nvidia-smi",
                        "--query-gpu=utilization.gpu",
                        "--format=csv,noheader,nounits",
                    ],
                    timeout=1,
                ).splitlines()[0]
            )
    except (ValueError, OSError, IndexError, subprocess.SubprocessError):
        pass
    return dict(
        cpu=cpu,
        cores=cores,
        mem=round(used * 100 / total, 1),
        used=used,
        total=total,
        free=disk.free,
        disk=disk.total,
        temp=max(temps, default=None),
        gpu=gpu,
    )
