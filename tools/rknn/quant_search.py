#!/usr/bin/env python3
"""混合量化搜索：一次校准（hybrid step1），多次 step2，在仿真器上逐个评估。

每个变体 = 一组保持 FP16 的张量。检测头 3 个卷积始终是 FP16（与 convert.py 一致）。
变体写成 JSON 列表：[{"name": "...", "fp16": ["/m/model.2/", "/m/model.17/cv3/conv/Conv_output_0", ...]}]
  写法同 convert.py --fp16-layers：完整张量名、以 "/" 结尾的前缀（"/m/model.2/" 不会匹配 model.20）、@预设。
特殊变体：
  {"name": "sens", "sensitivity": true}  对每个 block（/m/model.0/ ... /m/model.23/）单独做 FP16，
                                          用来找对角点误差最敏感的 block。

指标与 eval.py 相同（head 平均角点误差、det 漏检/多检），评估帧与校准帧错开。
需要先用 convert.py --mode hybrid 生成 <work-dir>/0526_heads.{model,data,quantization.cfg}
和 <work-dir>/0526_fp32.onnx。

  python -I tools/rknn/quant_search.py --work-dir out --video video/test.mp4 \
      --variants variants.json --frames 20 --out out/search.jsonl
"""
from __future__ import annotations

import argparse
import json
import re
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import convert  # noqa: E402
import ne_rknn_common as C  # noqa: E402
from eval import GATE_MEAN_PX, corner_err, match_dets, stats  # noqa: E402


def build_variant(work: Path, cfg: Path):
    from rknn.api import RKNN

    rknn = RKNN(verbose=False)
    base = work / convert.CUT_NAME
    convert._check("hybrid_step2", rknn.hybrid_quantization_step2(
        model_input=f"{base}.model", data_input=f"{base}.data", model_quantization_cfg=str(cfg)))
    convert._check("init_runtime", rknn.init_runtime(target=None))
    return rknn


def evaluate(rknn, inputs, refs, thr):
    cerr, per_head = [], {8: [], 16: [], 32: []}
    n_ref = n_got = miss = extra = 0
    det_err = []
    sizes = [(C.INPUT_SIZE // s) ** 2 * C.NUM_ANCHORS for s, _ in C.HEADS]
    bounds = np.cumsum([0] + sizes)
    for (fi, bgr, rgb), ref in zip(inputs, refs):
        outs = rknn.inference(inputs=[rgb[None]], data_format="nhwc")
        outs = sorted(outs, key=lambda t: -t.shape[2])
        rows = C.decode_heads(outs)
        sel = ref[:, 8] >= thr
        if sel.any():
            e = corner_err(rows[sel, :8], ref[sel, :8])
            cerr.append(e.ravel())
            idx = np.nonzero(sel)[0]
            for k, (s, _) in enumerate(C.HEADS):
                m = (idx >= bounds[k]) & (idx < bounds[k + 1])
                per_head[s].append(e[m].ravel())
        h, w = bgr.shape[:2]
        d_ref, d_got = C.postprocess(ref, w, h), C.postprocess(rows, w, h)
        pairs, m, x = match_dets(d_ref, d_got)
        n_ref += len(d_ref)
        n_got += len(d_got)
        miss += m
        extra += x
        det_err += [corner_err(r["pts"], g["pts"]) for r, g in pairs]
    cat = (lambda xs: np.concatenate(xs) if xs else np.zeros(0))
    head = stats(cat(cerr))
    return {"head_corner_px_640": head,
            "head_by_stride_mean": {s: float(cat(v).mean()) if cat(v).size else None
                                    for s, v in per_head.items()},
            "det_ref": n_ref, "det_got": n_got, "det_missing": miss, "det_extra": extra,
            "det_corner_px_orig": stats(cat(det_err)),
            "pass": bool(head.get("n", 0) > 0 and head["mean"] < GATE_MEAN_PX)}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--work-dir", type=Path, required=True)
    ap.add_argument("--video", type=Path, required=True)
    ap.add_argument("--variants", type=Path, required=True)
    ap.add_argument("--frames", type=int, default=20)
    ap.add_argument("--out", type=Path, required=True, help="结果 JSONL（追加）")
    args = ap.parse_args()

    import onnxruntime as ort

    work = args.work_dir.resolve()
    src_cfg = (work / f"{convert.CUT_NAME}.quantization.cfg").read_text()
    tensors = convert.cfg_tensors(src_cfg)
    heads = list(C.HEAD_OUTPUT_NAMES)

    variants = []
    for v in json.loads(args.variants.read_text()):
        if v.get("sensitivity"):
            blocks = sorted({int(m) for m in re.findall(r"^/m/model\.(\d+)/", "\n".join(tensors), re.M)})
            variants += [{"name": f"sens_b{b}", "fp16": [f"/m/model.{b}/"]} for b in blocks if b != 24]
        else:
            variants.append(v)

    n = C.video_frame_count(args.video)
    frames = C.read_frames(args.video, convert.eval_indices(n, args.frames))
    so = ort.SessionOptions()
    so.intra_op_num_threads = 4
    sess = ort.InferenceSession(str(work / "0526_fp32.onnx"), so, providers=["CPUExecutionProvider"])
    inputs = [(i, bgr, C.letterbox(bgr)) for i, bgr in frames]
    refs = [sess.run(None, {"images": C.to_onnx_input(rgb)})[0][0] for _, _, rgb in inputs]
    thr = C.obj_logit_threshold()
    print(f"[search] {len(inputs)} eval frames, {len(variants)} variants, {len(tensors)} tensors")

    vdir = work / "variants"
    vdir.mkdir(exist_ok=True)
    n_conv = sum(1 for t in tensors if t.endswith("/Conv_output_0"))
    for v in variants:
        fp16 = convert.expand_layers(heads + list(v.get("fp16", [])), tensors)
        cfg = vdir / f"{v['name']}.quantization.cfg"
        convert.write_custom_cfg(src_cfg, fp16, cfg)
        t0 = time.time()
        rknn = build_variant(work, cfg)
        try:
            if v.get("export"):
                convert._check("export_rknn", rknn.export_rknn(str(vdir / f"{v['name']}.rknn")))
            res = evaluate(rknn, inputs, refs, thr)
        finally:
            rknn.release()
        n_conv16 = sum(1 for t in fp16 if t.endswith("/Conv_output_0"))
        rec = dict(name=v["name"], fp16_items=v.get("fp16", []), n_fp16_tensors=len(fp16),
                   conv_fp16=f"{n_conv16}/{n_conv}", frames=len(inputs),
                   seconds=round(time.time() - t0, 1), **res)
        h = res["head_corner_px_640"]
        print(f"[{v['name']}] head mean {h['mean']:.3f} p95 {h['p95']:.3f} "
              f"by stride {res['head_by_stride_mean']} det {res['det_got']}/{res['det_ref']} "
              f"miss {res['det_missing']} extra {res['det_extra']} conv16 {rec['conv_fp16']} "
              f"({rec['seconds']} s)", flush=True)
        with args.out.open("a") as f:
            f.write(json.dumps(rec, ensure_ascii=False) + "\n")


if __name__ == "__main__":
    main()
