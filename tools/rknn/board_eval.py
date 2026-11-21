#!/usr/bin/env python3
"""在 RK3576 板子上用真实 NPU 检查精度（不需要 adb / rknn_server）。

板子上只需要 rknnlite 2.3.0 + onnxruntime + numpy（用不到 cv2：板子上 apt 的 python3-opencv
和 ~/.local 里 pip 装的 numpy 2.x 不兼容，这里用一个空的 cv2 模块顶替）。
指标与 eval.py 的 head 指标相同：onnxruntime FP32 里 obj logit >= 阈值的锚框位置，
比较解码后 4 个角点的欧氏距离（640 输入坐标系），门限：平均 < 0.5 px。

1. PC / 服务器上导出评估帧（与 eval.py 同一组帧）：
     python -I tools/rknn/eval.py --onnx model/0526.onnx --video video/test.mp4 --work-dir out \
         --modes hybrid --save-inputs out/eval_inputs.npz
2. 把 out/eval_inputs.npz、out/0526_fp32.onnx、tools/rknn/ 和 .rknn 拷到板子上：
     python3 tools/rknn/board_eval.py --inputs eval_inputs.npz --onnx 0526_fp32.onnx \
         --models 0526.rknn 0526_fp16.rknn
"""
from __future__ import annotations

import argparse
import json
import sys
import types
from pathlib import Path

sys.modules.setdefault("cv2", types.ModuleType("cv2"))  # decode_heads 不需要 cv2
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np  # noqa: E402
import ne_rknn_common as C  # noqa: E402

GATE_MEAN_PX = 0.5


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--inputs", type=Path, required=True, help="eval.py --save-inputs 生成的 npz")
    ap.add_argument("--onnx", type=Path, required=True, help="convert.py 生成的 0526_fp32.onnx")
    ap.add_argument("--models", type=Path, nargs="+", required=True)
    ap.add_argument("--core", default="0", choices=["auto", "0", "1", "0_1"])
    args = ap.parse_args()

    import onnxruntime as ort
    from rknnlite.api import RKNNLite

    core = {"auto": RKNNLite.NPU_CORE_AUTO, "0": RKNNLite.NPU_CORE_0,
            "1": RKNNLite.NPU_CORE_1, "0_1": RKNNLite.NPU_CORE_0_1}[args.core]
    rgb = np.load(args.inputs)["rgb"]
    sess = ort.InferenceSession(str(args.onnx), providers=["CPUExecutionProvider"])
    refs = [sess.run(None, {"images": C.to_onnx_input(x)})[0][0] for x in rgb]
    thr = C.obj_logit_threshold()
    ok = True
    for model in args.models:
        r = RKNNLite(verbose=False)
        if r.load_rknn(str(model)) != 0 or r.init_runtime(core_mask=core) != 0:
            raise RuntimeError(f"cannot load {model}")
        errs, obj, cls_ok, color_ok = [], [], [], []
        try:
            for x, ref in zip(rgb, refs):
                outs = sorted(r.inference(inputs=[x[None]], data_format="nhwc"), key=lambda t: -t.shape[2])
                rows = C.decode_heads(outs)
                sel = ref[:, 8] >= thr
                d = (rows[sel, :8] - ref[sel, :8]).reshape(-1, 4, 2)
                errs.append(np.sqrt((d ** 2).sum(-1)).ravel())
                obj.append(np.abs(rows[sel, 8] - ref[sel, 8]))
                color_ok.append(np.argmax(rows[sel, 9:13], 1) == np.argmax(ref[sel, 9:13], 1))
                cls_ok.append(np.argmax(rows[sel, 13:22], 1) == np.argmax(ref[sel, 13:22], 1))
        finally:
            r.release()
        e = np.concatenate(errs)
        res = {"model": model.name, "frames": len(rgb), "n": int(e.size),
               "head_corner_px_640": {"mean": float(e.mean()), "p95": float(np.percentile(e, 95)),
                                      "max": float(e.max())},
               "head_obj_logit_abs_mean": float(np.concatenate(obj).mean()),
               "head_color_argmax_agree": float(np.concatenate(color_ok).mean()),
               "head_class_argmax_agree": float(np.concatenate(cls_ok).mean()),
               "pass": bool(e.mean() < GATE_MEAN_PX)}
        ok &= res["pass"]
        print(json.dumps(res))
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
