"""ne_vision RKNN 工具公共部分：常量、letterbox、检测头解码、后处理。

这里的实现与 C++ 后端 ne_vision/backends/src/ne_detector_adl_rknn/ne_rknn_decode.cpp
逐行对应（以 NX 上验证过的 TRT 后端为准），修改任意一边都要同步另一边。
"""
from __future__ import annotations

import math
from pathlib import Path

import cv2
import numpy as np

INPUT_SIZE = 640
PAD_VALUE = 128
ROW_CHANNELS = 22  # 0-7 角点 LT,LB,RB,RT；8 obj logit；9-12 颜色；13-21 类别
NUM_ANCHORS = 3
HEAD_CHANNELS = NUM_ANCHORS * ROW_CHANNELS  # 66

# (stride, [w0,h0,w1,h1,w2,h2])，与 ONNX 里 /m/model.24 的常数一致（convert.py 会核对）
HEADS = (
    (8, (10, 13, 16, 30, 33, 23)),
    (16, (30, 61, 62, 45, 59, 119)),
    (32, (116, 90, 156, 198, 373, 326)),
)
HEAD_OUTPUT_NAMES = [f"/m/model.24/m.{i}/Conv_output_0" for i in range(3)]

LABELS = ("7", "1", "2", "3", "4", "5", "outpost", "ignore", "base")
CONF_THRESHOLD = 0.65
NMS_THRESHOLD = 0.45


def obj_logit_threshold(conf: float = CONF_THRESHOLD) -> float:
    """sigmoid(x) >= conf  <=>  x >= log(conf / (1 - conf))。"""
    return math.log(conf / (1.0 - conf))


def letterbox_params(src_w: int, src_h: int, dst_w: int = INPUT_SIZE, dst_h: int = INPUT_SIZE):
    """返回 (scale, resized_w, resized_h, pad_x, pad_y)，整数补边，与 C++ 一致。
    dst_w x dst_h 是模型输入尺寸（默认 640x640；480 版模型是 640x480，W=640、H=480）。"""
    scale = min(dst_w / src_w, dst_h / src_h)
    rw = min(dst_w, int(math.floor(src_w * scale + 0.5)))  # 与 C++ 相同的四舍五入
    rh = min(dst_h, int(math.floor(src_h * scale + 0.5)))
    return scale, rw, rh, (dst_w - rw) // 2, (dst_h - rh) // 2


def crop_aspect(bgr: np.ndarray, aspect=None) -> np.ndarray:
    """居中裁成 aspect=(w, h) 的宽高比（例如 (4, 3)，模拟 1440x1080 相机）；None 不裁。"""
    if not aspect:
        return bgr
    h, w = bgr.shape[:2]
    aw, ah = aspect
    if w * ah > h * aw:  # 太宽，裁左右
        nw = h * aw // ah
        x0 = (w - nw) // 2
        return bgr[:, x0:x0 + nw]
    nh = w * ah // aw
    y0 = (h - nh) // 2
    return bgr[y0:y0 + nh]


def letterbox(bgr: np.ndarray, dst_w: int = INPUT_SIZE, dst_h: int = INPUT_SIZE) -> np.ndarray:
    """BGR 原图 -> dst_h x dst_w x 3 uint8 RGB（NHWC 去掉 batch），补边值 128。"""
    h, w = bgr.shape[:2]
    _, rw, rh, px, py = letterbox_params(w, h, dst_w, dst_h)
    canvas = np.full((dst_h, dst_w, 3), PAD_VALUE, dtype=np.uint8)
    resized = cv2.resize(bgr, (rw, rh), interpolation=cv2.INTER_LINEAR)
    canvas[py:py + rh, px:px + rw] = cv2.cvtColor(resized, cv2.COLOR_BGR2RGB)
    return canvas


def to_onnx_input(rgb_hwc: np.ndarray) -> np.ndarray:
    """uint8 RGB HWC -> float32 1x3xHxW，除以 255（RKNN 里由 std=255 完成）。"""
    return np.ascontiguousarray(rgb_hwc.transpose(2, 0, 1)[None], dtype=np.float32) / 255.0


def decode_heads(heads) -> np.ndarray:
    """3 个 1x66xHxW 检测头 -> Nx22（640x640 输入时 N=25200），行顺序与 ONNX output 相同
    （head, anchor, y, x）。H、W 取自张量本身，非正方形输入（640x480）同样适用。

    k=0..7: raw * anchor_w/h + grid_x/y * stride（没有 0.5 偏移，网络里也没有 sigmoid）；
    k=8..21: 原样输出。
    """
    rows = []
    for (stride, anchors), t in zip(HEADS, heads):
        t = np.asarray(t, dtype=np.float32)
        _, c, h, w = t.shape
        assert c == HEAD_CHANNELS, t.shape
        t = t.reshape(NUM_ANCHORS, ROW_CHANNELS, h, w).transpose(0, 2, 3, 1).copy()
        aw = np.asarray(anchors[0::2], dtype=np.float32)[:, None, None, None]
        ah = np.asarray(anchors[1::2], dtype=np.float32)[:, None, None, None]
        gx = (np.arange(w, dtype=np.float32) * stride)[None, None, :, None]
        gy = (np.arange(h, dtype=np.float32) * stride)[None, :, None, None]
        t[..., 0:8:2] = t[..., 0:8:2] * aw + gx
        t[..., 1:8:2] = t[..., 1:8:2] * ah + gy
        rows.append(t.reshape(-1, ROW_CHANNELS))
    return np.concatenate(rows, axis=0)


def postprocess(rows: np.ndarray, src_w: int, src_h: int,
                conf: float = CONF_THRESHOLD, nms: float = NMS_THRESHOLD,
                dst_w: int = INPUT_SIZE, dst_h: int = INPUT_SIZE):
    """Nx22 -> 装甲板列表（原图坐标），逻辑与 TRT 后端 decoder 一致。
    dst_w x dst_h 是模型输入尺寸（letterbox 目标），用于把坐标还原到原图。

    返回 [{"pts": (8,) 原图坐标, "pts640": (8,) 模型输入坐标, "color": 'R'/'B',
           "label": str, "obj": float, "score": float}]
    """
    thr = obj_logit_threshold(conf)
    keep = np.nonzero(rows[:, 8] >= thr)[0]
    boxes, scores, cands = [], [], []
    for i in keep:
        r = rows[i]
        color = int(np.argmax(r[9:13]))
        if color in (2, 3):
            continue
        cls = int(np.argmax(r[13:22]))
        pts = r[0:8].copy()
        xs, ys = pts[0::2], pts[1::2]
        x0, y0, x1, y1 = xs.min(), ys.min(), xs.max(), ys.max()
        # 与 TRT 相同：cv::Rect(int) 截断
        boxes.append([int(x0), int(y0), int(x1 - x0), int(y1 - y0)])
        # 与 TRT 相同的潜在 bug：NMS 分数是最大类别的原始 logit，而不是概率
        scores.append(float(r[13 + cls]))
        cands.append((pts, color, cls, float(r[8])))
    if not cands:
        return []
    idx = np.asarray(cv2.dnn.NMSBoxes(boxes, scores, conf, nms)).reshape(-1)
    scale, _, _, px, py = letterbox_params(src_w, src_h, dst_w, dst_h)
    out = []
    for j in idx:
        pts, color, cls, obj = cands[int(j)]
        label = LABELS[cls]
        if label == "ignore":
            continue
        orig = pts.copy()
        orig[0::2] = np.clip((orig[0::2] - px) / scale, 0, src_w - 1)
        orig[1::2] = np.clip((orig[1::2] - py) / scale, 0, src_h - 1)
        out.append({"pts": orig, "pts640": pts, "color": "R" if color == 1 else "B",
                    "label": label, "obj": obj, "score": scores[int(j)]})
    return out


def read_frames(video: Path, indices):
    """按帧号读取视频帧（BGR），返回 [(帧号, 图像)]。"""
    cap = cv2.VideoCapture(str(video))
    if not cap.isOpened():
        raise FileNotFoundError(video)
    wanted = sorted(set(int(i) for i in indices))
    frames = {}
    i = pos = 0
    while pos < len(wanted):
        ok, frame = cap.read()
        if not ok:
            break
        if i == wanted[pos]:
            frames[i] = frame
            pos += 1
        i += 1
    cap.release()
    return [(k, frames[k]) for k in wanted if k in frames]


def video_frame_count(video: Path) -> int:
    cap = cv2.VideoCapture(str(video))
    n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    cap.release()
    return n
