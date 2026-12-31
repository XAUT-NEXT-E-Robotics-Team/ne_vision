import hashlib
import io
import math
import os
import tempfile
from pathlib import Path
from threading import Lock

from ruamel.yaml import YAML
from ruamel.yaml.error import YAMLError

LABELS = dict(
    auto_aim="自瞄",
    main="基础参数",
    detector="识别器",
    tracker_2d="二维跟踪",
    tracker_3d="三维跟踪",
    ne_planner="轨迹规划",
    web_debug="网页调试",
    rerun_debug="Rerun 调试",
    hardware="硬件",
    adl="神经网络检测",
    sion_model="车辆模型",
    isla="轨迹参数",
    fx="水平焦距（像素）",
    fy="垂直焦距（像素）",
    cx="主点横坐标",
    cy="主点纵坐标",
    k1="一阶径向畸变",
    k2="二阶径向畸变",
    k3="三阶径向畸变",
    p1="切向畸变 1",
    p2="切向畸变 2",
    x="X 方向（米）",
    y="Y 方向（米）",
    z="Z 方向（米）",
    p="俯仰角（度）",
    camera="相机",
    camera_matrix="内参",
    dist_coeffs="畸变",
    serial="串口",
    muzzle="发射机构",
    rm="比赛参数",
    armor="装甲板",
    gimbal_to_camera="相机外参",
    gimbal_to_muzzle="发射机构外参",
    enable="启用",
    type="模式",
    jpeg_quality="JPEG 质量",
    image_scale="图像缩放比例",
    name="名称",
    path="路径",
    socket_path="本地套接字",
    max_fps="预览帧率上限",
    host="监听地址",
    port="端口",
    auth_enabled="启用访问令牌",
    auto_start_vision="启动时运行视觉",
    auto_restart="异常退出后重启",
    log_file="日志文件",
    adapter="适配器",
    executable="可执行文件",
    args="启动参数",
    config="视觉配置路径",
    simulation="仿真配置路径",
    recording="录制管理",
    policy="保留策略",
    max_total_gb="容量上限 GB",
    auto_record_on_start="连接时自动录制",
    max_segment_min="分段时长 min",
    max_segment_gb="分段容量 GB",
    save_dir="保存位置",
    small="小装甲板",
    large="大装甲板",
    outpost="前哨站",
    r="旋转",
    t="平移",
    baud_rate="波特率",
    model_path="模型路径",
    use_sim_serial="模拟串口",
    image_orientation="安装方向",
    pixel_format="像素格式",
    width="宽度",
    height="高度",
    exposure_us="曝光时间",
    gain_db="增益",
    ball_type="弹丸类型",
    init_R="初始半径",
    init_omega="初始角速度",
    # === [AI实现] 开始 ===
    imu_angle_std_deg="云台姿态标准差（度）",
    sync_jitter_ms="同步残差标准差（毫秒）",
    tau_z="高度时间常数（秒）",
    tau_R="半径时间常数（秒）",
    m0_S_a="平稳模式平移谱密度",
    m0_S_beta="平稳模式旋转谱密度",
    m1_S_a="平移机动模式平移谱密度",
    m1_S_beta="平移机动模式旋转谱密度",
    m2_S_a="旋转机动模式平移谱密度",
    m2_S_beta="旋转机动模式旋转谱密度",
    # === [AI实现] 结束 ===
    var_z="高度方差",
    var_R="半径方差",
    var_a_min="最小加速度方差",
    var_a_max="最大加速度方差",
    var_beta_min="最小角加速度方差",
    var_beta_max="最大角加速度方差",
    additional_predict_time="额外预测时间",
    muzzle_yaw_offset_deg="枪口 Yaw 静态偏置（度）",  # [AI实现]
    muzzle_pitch_offset_deg="枪口 Pitch 静态偏置（度）",  # [AI实现]
    lost_count_threshold="丢失帧数阈值",
    detector_variance="识别方差",
)
ENUM = dict(
    type=["online", "file"],
    policy=["limit_total_size", "latest_only"],
    baud_rate=[9600, 57600, 115200, 230400, 460800, 921600],
    image_orientation=["NORMAL", "ROTATE_180"],
    pixel_format=[
        "AUTO",
        "MONO8",
        "BAYER_RG8",
        "BAYER_BG8",
        "BAYER_GB8",
        "BAYER_GR8",
        "RGB8",
        "BGR8",
    ],
    ball_type=["small", "large"],
)
LIMITS = dict(
    jpeg_quality=(0, 100),
    max_fps=(1, 50),
    port=(1, 65535),
    waypoint_num=(2, None),
    sample_num=(0, None),
    init_alpha=(0, 1),
    imu_angle_std_deg=(0, None),  # [AI实现]
    sync_jitter_ms=(0, None),  # [AI实现]
    muzzle_yaw_offset_deg=(-15, 15),  # [AI实现]
    muzzle_pitch_offset_deg=(-15, 15),  # [AI实现]
    width=(0, None),
    height=(0, None),
)
for key in [
    # === [AI实现] 开始 ===
    "tau_z", "tau_R",
    "m0_S_a", "m0_S_beta", "m1_S_a", "m1_S_beta", "m2_S_a", "m2_S_beta",
    # === [AI实现] 结束 ===
    "max_segment_min",
    "max_segment_gb",
    "max_total_gb",
    "fx",
    "fy",
    "waypoint_T",
    "w_p_yaw",
    "w_p_pitch",
    "w_a_yaw",
    "w_a_pitch",
]:
    LIMITS[key] = (1e-12, None)


def schema(tree):
    out = {}
    for k, v in tree.items():
        if not isinstance(k, str):
            raise ValueError("Keys must be strings")
        comment = tree.ca.items.get(k, [])
        hint = (
            comment[2].value.splitlines()[0].strip("# ")
            if len(comment) > 2 and comment[2]
            else ""
        )
        kind = next(
            (
                t
                for cls, t in [
                    (bool, "bool"),
                    (int, "int"),
                    (float, "float"),
                    (str, "str"),
                    (dict, "group"),
                    (list, "list"),
                ]
                if isinstance(v, cls)
            ),
            None,
        )
        if k.startswith(("var_", "w_")) and kind == "int":
            kind = "float"
        if not kind:
            raise ValueError(k)
        lo, hi = (
            LIMITS.get(k, (None, None)) if kind in ("int", "float") else (None, None)
        )
        title = LABELS.get(k, hint or k)
        if "p" in tree and "r" in tree:
            title = {"r": "横滚角（度）", "y": "偏航角（度）"}.get(k, title)
        if k == "hardware" and kind == "str":
            title = "硬件配置路径"
        if k == "port" and kind == "str":
            title = "串口设备"
        out[k] = dict(
            label=title,
            hint=hint or LABELS.get(k, k),
            type=kind,
            min=lo,
            max=hi,
            options=ENUM.get(k),
            children=schema(v) if kind == "group" else None,
        )
    return out


def merge(tree, data, spec):
    if not isinstance(data, dict) or set(data) != set(spec):
        raise ValueError("请保留原有配置键")
    for k, v in data.items():
        s = spec[k]
        kind = s["type"]
        if kind == "group":
            merge(tree[k], v, s["children"])
            continue
        valid = {
            "int": isinstance(v, int) and not isinstance(v, bool),
            "float": isinstance(v, (int, float)) and not isinstance(v, bool),
            "str": isinstance(v, str),
            "bool": isinstance(v, bool),
            "list": isinstance(v, list) and all(isinstance(x, str) for x in v)
            if isinstance(v, list)
            else False,
        }
        if not valid[kind] or (s["options"] and v not in s["options"]):
            raise ValueError(k)
        if kind in ("int", "float") and (
            not math.isfinite(v)
            or s["min"] is not None
            and v < s["min"]
            or s["max"] is not None
            and v > s["max"]
        ):
            raise ValueError(k)
        if k == "socket_path" and (not v.startswith("/") or len(v.encode()) >= 104):
            raise ValueError("套接字需要使用短于 104 字节的绝对路径")
        if (
            k in ("host", "save_dir", "executable", "config", "simulation", "name")
            and not v.strip()
        ):
            raise ValueError(k)
        if k in ("fire_control_scale_pitch", "fire_control_scale_yaw") and v < 0:
            raise ValueError(k)
        if k in ("width", "height") and kind == "float" and v <= 0:
            raise ValueError(k)
        if tree[k] != v:
            tree[k] = float(v) if kind == "float" else v
    if "waypoint_T" in tree and not 0 <= tree["last_traj_valid_delta"] <= tree[
        "waypoint_T"
    ] * (tree["waypoint_num"] - 1):
        raise ValueError("last_traj_valid_delta")


def atomic(p, text):
    with tempfile.NamedTemporaryFile("w", dir=p.parent, delete=False) as f:
        f.write(text)
        f.flush()
        os.fsync(f.fileno())
    try:
        os.replace(f.name, p)
    finally:
        Path(f.name).unlink(missing_ok=True)


class Config:
    def __init__(self, paths):
        self.paths = paths
        self.lock = Lock()

    def edit(self, name, body=None):
        with self.lock:
            if name not in self.paths:
                raise ValueError(name)
            p = self.paths[name].resolve()
            raw = p.read_text()
            y = YAML(typ="rt")
            y.preserve_quotes = True
            y.width = 4096
            try:
                tree = y.load(raw)
                spec = schema(tree)
                rev = hashlib.sha256(raw.encode()).hexdigest()
                if body is None:
                    return dict(raw=raw, data=tree, schema=spec, revision=rev)
                if body.get("revision") != rev:
                    raise ValueError("文件已变更，请重新加载")
                if "raw" in body:
                    new = body["raw"]
                    merge(tree, y.load(new), spec)
                else:
                    merge(tree, body.get("data"), spec)
                    buf = io.StringIO()
                    y.dump(tree, buf)
                    new = buf.getvalue()
                YAML(typ="safe").load(new)
            except (YAMLError, AttributeError, TypeError, RecursionError) as e:
                raise ValueError(str(e)) from e
            atomic(p.with_suffix(".yaml.bak"), raw)
            atomic(p, new)
            return dict(saved=True)
