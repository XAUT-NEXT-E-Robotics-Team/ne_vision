#!/usr/bin/env python3
"""对比 RKNN 输出与 onnxruntime（FP32，原始完整模型）的角点误差。

参考端：onnxruntime 跑原始完整模型（<work-dir>/0526_fp32.onnx，640x640 letterbox）。
RKNN 侧：
  默认用 rknn-toolkit2 仿真器（不需要板子）。仿真器不能加载 .rknn，所以会按 convert.py
  的同样流程重新构建（hybrid 复用 convert.py 生成的 .model/.data/.cfg，不重新校准）。
  --target rk3576 时改为 load_rknn + 连接板子（adb + rknn_server）在 NPU 上跑。
  --board-outputs 评估 board_eval.py --save-outputs 在板子上保存的检测头输出。
  模型输入尺寸取自 <work-dir>/0526_heads.onnx（convert.py --input-size），可以不是 640x640。

指标：
  head   ：（仅 640x640 输入）onnxruntime 里 obj logit >= 阈值的每个锚框位置，比较解码后的 4 个角点
            （640 输入坐标系，欧氏距离），以及 obj/颜色/类别。
  det    ：两边各自跑完整后处理（与 C++ 一致），按角点距离匹配检测结果，报告漏检/多检和
            角点误差：原图坐标系（det_corner_px_orig）以及按 640x640 letterbox 的缩放换算到
            640 输入坐标系（det_corner_px_640）。非正方形输入时 stride 32 的网格和 640x640 对不齐，
            无法逐锚框比较，只能用 det 指标。
  门限   ：head 平均 < 0.5 px（仅 640x640），det_corner_px_640 平均 < 0.5 px，且没有漏检/多检。
评估帧与校准帧错开（offset），不重叠。--crop-aspect 4:3 把 16:9 的 test.mp4 居中裁成 4:3，
模拟 1440x1080 相机（640x480 输入时没有补边）。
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
SQUARE = (C.INPUT_SIZE, C.INPUT_SIZE)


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


class Metrics:
    """逐帧累加 head / det 指标。ref 是 onnxruntime 640x640 的 25200x22 输出，
    rows 是被测模型解码后的 Nx22（输入尺寸 size=(W, H)）。"""

    def __init__(self, size=SQUARE):
        self.size = tuple(size)
        self.square = self.size == SQUARE
        self.thr = C.obj_logit_threshold()
        self.cerr, self.obj, self.color, self.cls = [], [], [], []
        self.by_stride = {s: [] for s, _ in C.HEADS}
        self.det_err, self.det_err640 = [], []
        self.miss_obj, self.extra_obj = [], []
        self.in_cerr, self.in_obj = [], []
        self.n_ref = self.n_got = self.miss = self.extra = self.color_mis = self.label_mis = 0
        sizes = [(C.INPUT_SIZE // s) ** 2 * C.NUM_ANCHORS for s, _ in C.HEADS]
        self.bounds = np.cumsum([0] + sizes)

    def add(self, rows, ref, bgr, ref_dets=None, ref_in=None):
        """ref_in：同一输入尺寸的 onnxruntime FP32 切头模型解码结果（非正方形输入时用来
        逐锚框比较，只反映量化误差，不含输入尺寸带来的差异）。"""
        if ref_in is not None:
            sel = ref_in[:, 8] >= self.thr
            if sel.any():
                self.in_cerr.append(corner_err(rows[sel, :8], ref_in[sel, :8]).ravel())
                self.in_obj.append(np.abs(rows[sel, 8] - ref_in[sel, 8]))
        if self.square:
            sel = ref[:, 8] >= self.thr
            if sel.any():
                e = corner_err(rows[sel, :8], ref[sel, :8])
                self.cerr.append(e.ravel())
                self.obj.append(np.abs(rows[sel, 8] - ref[sel, 8]))
                self.color.append(np.argmax(rows[sel, 9:13], 1) == np.argmax(ref[sel, 9:13], 1))
                self.cls.append(np.argmax(rows[sel, 13:22], 1) == np.argmax(ref[sel, 13:22], 1))
                idx = np.nonzero(sel)[0]
                for k, (s, _) in enumerate(C.HEADS):
                    m = (idx >= self.bounds[k]) & (idx < self.bounds[k + 1])
                    self.by_stride[s].append(e[m].ravel())
        h, w = bgr.shape[:2]
        d_ref = ref_dets if ref_dets is not None else C.postprocess(ref, w, h)
        d_got = C.postprocess(rows, w, h, dst_w=self.size[0], dst_h=self.size[1])
        pairs, m, x = match_dets(d_ref, d_got)
        scale640 = C.letterbox_params(w, h)[0]
        self.n_ref += len(d_ref)
        self.n_got += len(d_got)
        self.miss += m
        self.extra += x
        mr, mg = {id(r) for r, _ in pairs}, {id(g) for _, g in pairs}
        self.miss_obj += [round(r["obj"], 3) for r in d_ref if id(r) not in mr]
        self.extra_obj += [round(g["obj"], 3) for g in d_got if id(g) not in mg]
        for r, g in pairs:
            e = corner_err(r["pts"], g["pts"])
            self.det_err.append(e)
            self.det_err640.append(e * scale640)
            self.color_mis += r["color"] != g["color"]
            self.label_mis += r["label"] != g["label"]

    def result(self):
        cat = (lambda xs: np.concatenate(xs) if xs else np.zeros(0))
        head = stats(cat(self.cerr)) if self.square else None
        det640 = stats(cat(self.det_err640))
        res = {
            "input_wh": list(self.size),
            "head_corner_px_640": head,
            "head_by_stride_mean": ({s: (float(cat(v).mean()) if cat(v).size else None)
                                     for s, v in self.by_stride.items()} if self.square else None),
            "head_obj_logit_abs": stats(cat(self.obj)) if self.square else None,
            "head_color_argmax_agree": float(cat(self.color).mean()) if self.color else None,
            "head_class_argmax_agree": float(cat(self.cls).mean()) if self.cls else None,
            "det_ref": self.n_ref, "det_got": self.n_got,
            "det_missing": self.miss, "det_extra": self.extra,
            "det_color_mismatch": int(self.color_mis), "det_label_mismatch": int(self.label_mis),
            "det_corner_px_orig": stats(cat(self.det_err)),
            "det_corner_px_640": det640,
            # 漏检的参考 obj logit / 多检的 obj logit（阈值 obj_logit_threshold≈0.619），看是否只是阈值附近翻转
            "det_missing_ref_obj": self.miss_obj, "det_extra_obj": self.extra_obj,
            "head_in_corner_px": stats(cat(self.in_cerr)) if self.in_cerr else None,
            "head_in_obj_logit_abs": stats(cat(self.in_obj)) if self.in_obj else None,
        }
        ok_det = (det640.get("n", 0) > 0 and det640["mean"] < GATE_MEAN_PX
                  and self.miss == 0 and self.extra == 0)
        ok_head = (not self.square) or (head.get("n", 0) > 0 and head["mean"] < GATE_MEAN_PX)
        res["pass"] = bool(ok_det and ok_head)
        return res

    def summary(self, name):
        r = self.result()
        d = r["det_corner_px_640"]
        txt = f"[{name}] "
        if r["head_corner_px_640"]:
            h = r["head_corner_px_640"]
            txt += f"head mean {h['mean']:.3f} p95 {h['p95']:.3f} max {h['max']:.2f} | "
        if r["head_in_corner_px"]:
            h, o = r["head_in_corner_px"], r["head_in_obj_logit_abs"]
            txt += (f"vs fp32-in corner {h['mean']:.3f}/{h['p95']:.3f}/{h['max']:.2f} "
                    f"obj {o['mean']:.3f}/{o['p95']:.3f}/{o['max']:.2f} | ")
        if d.get("n"):
            txt += f"det640 mean {d['mean']:.3f} p95 {d['p95']:.3f} max {d['max']:.2f} | "
        return txt + (f"det {r['det_got']}/{r['det_ref']} miss {r['det_missing']}{r['det_missing_ref_obj']} "
                      f"extra {r['det_extra']}{r['det_extra_obj']} | pass {r['pass']}")


def load_eval_frames(video: Path, count: int, crop=None):
    """eval 帧（与校准帧错开），可选居中裁剪。返回 [(帧号, BGR)]。"""
    n = C.video_frame_count(video)
    return [(i, C.crop_aspect(bgr, crop)) for i, bgr in C.read_frames(video, convert.eval_indices(n, count))]


def reference(work: Path, frames, threads=4):
    """onnxruntime FP32 640x640 参考输出和参考检测结果。"""
    import onnxruntime as ort

    so = ort.SessionOptions()
    so.intra_op_num_threads = threads
    sess = ort.InferenceSession(str(work / "0526_fp32.onnx"), so, providers=["CPUExecutionProvider"])
    refs = [sess.run(None, {"images": C.to_onnx_input(C.letterbox(bgr))})[0][0] for _, bgr in frames]
    dets = [C.postprocess(r, bgr.shape[1], bgr.shape[0]) for r, (_, bgr) in zip(refs, frames)]
    return refs, dets


def reference_in(work: Path, inputs, threads=4):
    """onnxruntime FP32 跑同一输入尺寸的切头模型（<work>/0526_heads.onnx），解码后的 Nx22。"""
    import onnxruntime as ort

    so = ort.SessionOptions()
    so.intra_op_num_threads = threads
    sess = ort.InferenceSession(str(work / f"{convert.CUT_NAME}.onnx"), so,
                                providers=["CPUExecutionProvider"])
    return [C.decode_heads(sess.run(C.HEAD_OUTPUT_NAMES, {"images": C.to_onnx_input(rgb)}))
            for _, _, rgb in inputs]


def parse_crop(text):
    return tuple(int(v) for v in text.split(":")) if text else None


class _Fn:
    def __init__(self, fn):
        self.fn = fn

    def __call__(self, rgb):
        return self.fn(rgb)

    def release(self):
        pass


class _Replay:
    """按帧顺序回放保存下来的检测头输出（板子上 board_eval.py --save-outputs）。"""

    def __init__(self, heads):
        self.heads, self.k = heads, 0

    def __call__(self, rgb):
        out = [h[self.k][None].astype(np.float32) for h in self.heads]  # 保存时去掉了 batch 维
        self.k += 1
        return out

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
        outs = sorted(outs, key=lambda t: -t.shape[2])  # stride 8, 16, 32
        return outs

    def release(self):
        self.rknn.release()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--onnx", type=Path, required=True,
                    help="原始完整模型 0526.onnx（FP16）；FP32 参考用 convert.py 生成的 <work-dir>/0526_fp32.onnx")
    ap.add_argument("--video", type=Path, default=None)
    ap.add_argument("--inputs", type=Path, default=None,
                    help="代替 --video：读 --save-inputs 保存的 npz（原始帧 + 模型输入），"
                         "不同机器的视频解码结果可能不同，板上评估要用同一份帧")
    ap.add_argument("--work-dir", type=Path, default=Path("out"), help="convert.py 的输出目录")
    ap.add_argument("--modes", nargs="*", default=["fp16", "hybrid"], choices=["fp16", "hybrid"])
    ap.add_argument("--frames", type=int, default=60)
    ap.add_argument("--crop-aspect", default=None, help="评估帧先居中裁成这个宽高比，例如 4:3")
    ap.add_argument("--target", default=None, help="不填=仿真器；rk3576=连接板子")
    ap.add_argument("--device-id", default=None)
    ap.add_argument("--board-outputs", type=Path, nargs="*", default=[],
                    help="board_eval.py --save-outputs 保存的 npz（板子 NPU 的检测头输出）")
    ap.add_argument("--report", type=Path, default=None, help="JSON 报告输出路径")
    ap.add_argument("--dump-dir", type=Path, default=None,
                    help="保存 RKNN 输出的检测头（.f32）和帧，用于 C++ 解码对拍")
    ap.add_argument("--save-inputs", type=Path, default=None,
                    help="把评估帧（letterbox 后的 uint8 RGB NHWC）存成 npz，给 board_eval.py 在板子上用")
    args = ap.parse_args()

    import onnxruntime as ort

    work = args.work_dir.resolve()
    if not (work / "0526_fp32.onnx").is_file():
        ap.error(f"{work / '0526_fp32.onnx'} not found, run convert.py first")
    size = convert.model_input_wh(work)
    if args.inputs:
        z = np.load(args.inputs)
        if "bgr" not in z or tuple(z["rgb"].shape[1:3]) != (size[1], size[0]):
            ap.error(f"{args.inputs}: need bgr frames and {size[0]}x{size[1]} inputs")
        frames = list(zip(z["idx"].tolist(), z["bgr"]))
        inputs = [(i, bgr, rgb) for (i, bgr), rgb in zip(frames, z["rgb"])]
        src = args.inputs.name
    elif args.video:
        frames = load_eval_frames(args.video, args.frames, parse_crop(args.crop_aspect))
        inputs = [(i, bgr, C.letterbox(bgr, *size)) for i, bgr in frames]
        src = args.video.name
    else:
        ap.error("need --video or --inputs")
    print(f"[eval] {len(frames)} frames from {src}, model input {size[0]}x{size[1]}, "
          f"crop {args.crop_aspect}")
    if args.save_inputs:
        np.savez_compressed(args.save_inputs, idx=np.array([i for i, _, _ in inputs]),
                            rgb=np.stack([rgb for _, _, rgb in inputs]),
                            bgr=np.stack([bgr for _, bgr, _ in inputs]))
        print(f"[eval] saved {len(inputs)} inputs -> {args.save_inputs}")
    refs, ref_dets = reference(work, frames)
    refs_in = reference_in(work, inputs) if size != SQUARE else [None] * len(inputs)

    report = {"onnxruntime": ort.__version__, "frames": len(frames), "source": src,
              "crop_aspect": args.crop_aspect,
              "input_wh": list(size), "reference": "onnxruntime FP32 640x640 (0526_fp32.onnx)",
              "target": args.target or "simulator", "gate_mean_corner_px_640": GATE_MEAN_PX,
              "obj_logit_threshold": C.obj_logit_threshold(), "modes": {}}

    so = ort.SessionOptions()
    so.intra_op_num_threads = 4
    # name -> (工厂, 是否需要解码, 输入尺寸)
    runners = {}
    try:
        # 背景噪声：原始 FP16 ONNX（640x640）在 onnxruntime 上的误差（近似 TRT FP16 的精度水平）
        s16 = ort.InferenceSession(str(args.onnx), so, providers=["CPUExecutionProvider"])
        runners["onnx_fp16"] = (lambda: _Fn(lambda rgb: s16.run(
            None, {"images": C.to_onnx_input(rgb).astype(np.float16)})[0][0].astype(np.float32)),
            False, SQUARE)
    except Exception as e:  # CPU EP 不一定支持全部 FP16 算子
        print(f"[eval] skip onnx_fp16 baseline: {e}")
    if size != SQUARE:
        # 输入尺寸本身带来的差异（不量化）：onnxruntime FP32 直接跑改了输入尺寸的切头模型
        sin = ort.InferenceSession(str(work / f"{convert.CUT_NAME}.onnx"), so,
                                   providers=["CPUExecutionProvider"])
        runners[f"onnx_fp32_{size[0]}x{size[1]}"] = (lambda: _Fn(lambda rgb: sin.run(
            C.HEAD_OUTPUT_NAMES, {"images": C.to_onnx_input(rgb)})), True, size)
    for mode in args.modes:
        runners[mode] = (lambda mode=mode: RknnRunner(mode, work, args.target, args.device_id), True, size)
    for npz in args.board_outputs:
        z = np.load(npz)
        if list(z["idx"]) != [i for i, _, _ in inputs]:
            ap.error(f"{npz}: frames differ from this eval set")
        runners[f"board:{npz.stem}"] = (lambda z=z: _Replay([z["h0"], z["h1"], z["h2"]]), True, size)

    for name, (make, decode, rsize) in runners.items():
        runner = make()
        met = Metrics(rsize)
        try:
            for (fi, bgr, rgb), ref, dref, rin in zip(inputs, refs, ref_dets, refs_in):
                x = rgb if rsize == size else C.letterbox(bgr, *rsize)  # rgb 可能来自 --inputs
                heads = runner(x)
                rows = C.decode_heads(heads) if decode else heads
                if args.dump_dir and decode:
                    d = args.dump_dir / name.replace(":", "_")
                    d.mkdir(parents=True, exist_ok=True)
                    for k, t in enumerate(heads):
                        np.ascontiguousarray(t, dtype="<f4").tofile(d / f"{fi:05d}_head{k}.f32")
                    import cv2
                    cv2.imwrite(str(d / f"{fi:05d}.png"), bgr)
                met.add(rows, ref, bgr, dref, rin if rsize == size and decode else None)
        finally:
            runner.release()
        report["modes"][name] = met.result()
        print(met.summary(name), flush=True)
    text = json.dumps(report, indent=2, ensure_ascii=False)
    print(text)
    if args.report:
        args.report.write_text(text + "\n")


if __name__ == "__main__":
    main()
