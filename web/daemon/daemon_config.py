import os
import secrets
from pathlib import Path

from ruamel.yaml import YAML

WEB = Path(__file__).resolve().parents[1]
ROOT = WEB.parent


def resolve(path):
    return (ROOT / Path(path).expanduser()).resolve()


def load(path):
    cfg = YAML(typ="safe").load(path.read_text())
    adapter = cfg["adapter"]

    def reality(key):
        target = resolve(adapter[key])
        # 全新源码树尚未 install 时，也允许使用默认的源配置。
        if (
            not target.is_file()
            and adapter[key] == f"install/share/ne_vision_reality/config/{key}.yaml"
        ):
            return ROOT / f"adapters/ne_vision_reality/config/{key}.yaml"
        return target

    paths = dict(
        config=reality("config"),
        hardware=reality("hardware"),
        config_sim=resolve(adapter["simulation"]),
        daemon=path,
    )
    ros2_cfg = ROOT / "adapters/ros2/ne_vision_bringup/config/vision_ros2.yaml"
    if ros2_cfg.is_file():
        paths["vision_ros2"] = ros2_cfg
    return cfg, paths


def token():
    if os.getenv("NV_WEB_TOKEN"):
        return os.environ["NV_WEB_TOKEN"]
    p = Path.home() / ".config/ne-vision/token"
    p.parent.mkdir(mode=0o700, exist_ok=True, parents=True)
    if not p.exists():
        with os.fdopen(
            os.open(p, os.O_CREAT | os.O_WRONLY | os.O_EXCL, 0o600), "w"
        ) as f:
            f.write(secrets.token_urlsafe(24))
    return p.read_text().strip()
