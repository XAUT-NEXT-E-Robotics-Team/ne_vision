#!/usr/bin/env python3
"""对比 RKNN 输出与 onnxruntime（FP32，原始完整模型）的角点误差。

RKNN 侧：
  默认用 rknn-toolkit2 仿真器（不需要板子）。仿真器不能加载 .rknn，所以会按 convert.py
  的同样流程重新构建（hybrid 复用 convert.py 生成的 .model/.data/.cfg，不重新校准）。
  --target rk3576 时改为 load_rknn + 连接板子（adb + rknn_server）在 NPU 上跑。

指标：
  head   ：onnxruntime 里 obj logit >= 阈值的每个锚框位置，比较解码后的 4 个角点
            （640 输入坐标系，欧氏距离），以及 obj/颜色/类别。门限：平均角点误差 < 0.5 px。
  det    ：两边各自跑完整后处理（与 C++ 一致），按角点距离匹配检测结果，
            报告漏检/多检和原图坐标系下的角点误差。
评估帧与校准帧错开（offset），不重叠。
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import convert  # noqa: E402
import ne_rknn_common as C  # noqa: E402

GATE_MEAN_PX = 0.5


def corner_err(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """(...,8) -> (...,4) 每个角点的欧氏距离。"""
    d = (a - b).reshape(*a.shape[:-1], 4, 2)
    return np.sqrt((d ** 2).sum(-1))


def match_dets(ref, got, max_px=20.0):
    """贪心匹配：平均角点距离最小者优先（原图坐标）。返回 (pairs, n_missing, n_extra)。"""
    cost = [(float(corner_err(r["pts"], g["pts"]).mean()), i, j)
            for i, r in enumerate(ref) for j, g in enumerate(got)]
    cost.sort()
    used_r, used_g, pairs = set(), set(), []
    for c, i, j in cost:
        if c > max_px or i in used_r or j in used_g:
            continue
        used_r.add(i)
        used_g.add(j)
        pairs.append((ref[i], got[j]))
    return pairs, len(ref) - len(pairs), len(got) - len(pairs)


def stats(x):
    x = np.asarray(x, dtype=np.float64)
    if x.size == 0:
        return {"n": 0}
    return {"n": int(x.size), "mean": float(x.mean()), "p50": float(np.percentile(x, 50)),
            "p95": float(np.percentile(x, 95)), "max": float(x.max())}


class _Fn:
    def __init__(self, fn):
        self.fn = fn

    def __call__(self, rgb):
        return self.fn(rgb)

    def release(self):
        pass


class RknnRunner:
    def __init__(self, mode, work: Path, target, device_id):
        self.mode = mode
        if target:
            from rknn.api import RKNN
            self.rknn = RKNN(verbose=False)
            convert._check("load_rknn", self.rknn.load_rknn(str(work / f"0526_{mode}.rknn")))
        elif mode == "fp16":
            self.rknn = convert.build_fp16(work / f"{convert.CUT_NAME}.onnx")
        else:
            self.rknn = convert.build_hybrid(work)
        kw = {"target": target, "device_id": device_id} if target else {"target": None}
        if target:
            kw["core_mask"] = 0  # RKNN_NPU_CORE_AUTO
        convert._check("init_runtime", self.rknn.init_runtime(**kw))

    def __call__(self, rgb_hwc):
        outs = self.rknn.inference(inputs=[rgb_hwc[None]], data_format="nhwc")
        outs = sorted(outs, key=lambda t: -t.shape[2])  # 80, 40, 20
        return outs

    def release(self):
        self.rknn.release()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--onnx", type=Path, required=True,
                    help="原始完整模型 0526.onnx（FP16）；FP32 参考用 convert.py 生成的 <work-dir>/0526_fp32.onnx")
    ap.add_argument("--video", type=Path, required=True)
    ap.add_argument("--work-dir", type=Path, default=Path("out"), help="convert.py 的输出目录")
    ap.add_argument("--modes", nargs="+", default=["fp16", "hybrid"], choices=["fp16", "hybrid"])
    ap.add_argument("--frames", type=int, default=60)
    ap.add_argument("--target", default=None, help="不填=仿真器；rk3576=连接板子")
    ap.add_argument("--device-id", default=None)
    ap.add_argument("--report", type=Path, default=None, help="JSON 报告输出路径")
    ap.add_argument("--dump-dir", type=Path, default=None,
                    help="保存 RKNN 输出的检测头（.f32）和帧，用于 C++ 解码对拍")
    ap.add_argument("--save-inputs", type=Path, default=None,
                    help="把评估帧（letterbox 后的 uint8 RGB NHWC）存成 npz，给 board_eval.py 在板子上用")
    args = ap.parse_args()

    import onnxruntime as ort

    work = args.work_dir.resolve()
    n = C.video_frame_count(args.video)
    # 评估帧偏移半个步长；convert.py 建校准集时会去掉与（默认 60 个）评估帧重合的帧
    frames = C.read_frames(args.video, convert.eval_indices(n, args.frames))
    print(f"[eval] {len(frames)} frames from {args.video.name}")

    so = ort.SessionOptions()
    so.intra_op_num_threads = 4
    fp32_path = work / "0526_fp32.onnx"
    if not fp32_path.is_file():
        ap.error(f"{fp32_path} not found, run convert.py first")
    sess = ort.InferenceSession(str(fp32_path), so, providers=["CPUExecutionProvider"])
    inputs = [(i, bgr, C.letterbox(bgr)) for i, bgr in frames]
    if args.save_inputs:
        np.savez_compressed(args.save_inputs, idx=np.array([i for i, _, _ in inputs]),
                            rgb=np.stack([rgb for _, _, rgb in inputs]))
        print(f"[eval] saved {len(inputs)} inputs -> {args.save_inputs}")
    refs = [sess.run(None, {"images": C.to_onnx_input(rgb)})[0][0] for _, _, rgb in inputs]
    thr = C.obj_logit_threshold()

    report = {"onnxruntime": ort.__version__, "frames": len(frames),
              "reference": "onnxruntime FP32 (0526_fp32.onnx)",
              "target": args.target or "simulator", "gate_mean_corner_px_640": GATE_MEAN_PX,
              "obj_logit_threshold": thr, "modes": {}}

    # 背景噪声：原始 FP16 ONNX 在 onnxruntime 上的误差（近似 TRT FP16 的精度水平）
    runners = {}
    try:
        s16 = ort.InferenceSession(str(args.onnx), so, providers=["CPUExecutionProvider"])
        runners["onnx_fp16"] = lambda rgb: s16.run(
            None, {"images": C.to_onnx_input(rgb).astype(np.float16)})[0][0].astype(np.float32)
    except Exception as e:  # CPU EP 不一定支持全部 FP16 算子
        print(f"[eval] skip onnx_fp16 baseline: {e}")
    for mode in args.modes:
        runners[mode] = None

    for mode in runners:
        if mode == "onnx_fp16":
            runner, decode = _Fn(runners[mode]), False
        else:
            runner, decode = RknnRunner(mode, work, args.target, args.device_id), True
        cerr, obj_err, color_ok, cls_ok, det_err = [], [], [], [], []
        n_ref = n_got = miss = extra = color_mis = label_mis = 0
        try:
            for (fi, bgr, rgb), ref in zip(inputs, refs):
                heads = runner(rgb)
                rows = C.decode_heads(heads) if decode else heads
                if args.dump_dir and decode:
                    d = args.dump_dir / mode
                    d.mkdir(parents=True, exist_ok=True)
                    for k, t in enumerate(heads):
                        np.ascontiguousarray(t, dtype="<f4").tofile(d / f"{fi:05d}_head{k}.f32")
                    import cv2
                    cv2.imwrite(str(d / f"{fi:05d}.png"), bgr)
                sel = ref[:, 8] >= thr
                if sel.any():
                    cerr.append(corner_err(rows[sel, :8], ref[sel, :8]).ravel())
                    obj_err.append(np.abs(rows[sel, 8] - ref[sel, 8]))
                    color_ok.append(np.argmax(rows[sel, 9:13], 1) == np.argmax(ref[sel, 9:13], 1))
                    cls_ok.append(np.argmax(rows[sel, 13:22], 1) == np.argmax(ref[sel, 13:22], 1))
                h, w = bgr.shape[:2]
                d_ref = C.postprocess(ref, w, h)
                d_got = C.postprocess(rows, w, h)
                pairs, m, e = match_dets(d_ref, d_got)
                n_ref += len(d_ref)
                n_got += len(d_got)
                miss += m
                extra += e
                for r, g in pairs:
                    det_err.append(corner_err(r["pts"], g["pts"]))
                    color_mis += r["color"] != g["color"]
                    label_mis += r["label"] != g["label"]
        finally:
            runner.release()
        cat = (lambda xs: np.concatenate(xs) if xs else np.zeros(0))
        head = stats(cat(cerr))
        res = {
            "head_corner_px_640": head,
            "head_obj_logit_abs": stats(cat(obj_err)),
            "head_color_argmax_agree": float(cat(color_ok).mean()) if color_ok else None,
            "head_class_argmax_agree": float(cat(cls_ok).mean()) if cls_ok else None,
            "det_ref": n_ref, "det_got": n_got, "det_missing": miss, "det_extra": extra,
            "det_color_mismatch": int(color_mis), "det_label_mismatch": int(label_mis),
            "det_corner_px_orig": stats(np.concatenate(det_err) if det_err else []),
            "pass": bool(head.get("n", 0) > 0 and head["mean"] < GATE_MEAN_PX),
        }
        report["modes"][mode] = res
        print(f"[{mode}] " + json.dumps(res))
    text = json.dumps(report, indent=2, ensure_ascii=False)
    print(text)
    if args.report:
        args.report.write_text(text + "\n")


if __name__ == "__main__":
    main()
