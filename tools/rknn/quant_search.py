#!/usr/bin/env python3
"""混合量化搜索：一次校准（hybrid step1），多次 step2，在仿真器上逐个评估。

每个变体 = 一组保持 FP16 的张量。检测头 3 个卷积始终是 FP16（与 convert.py 一致）。
变体写成 JSON 列表：[{"name": "...", "fp16": ["/m/model.2/", "/m/model.17/cv3/conv/Conv_output_0", ...]}]
  写法同 convert.py --fp16-layers：完整张量名、以 "/" 结尾的前缀（"/m/model.2/" 不会匹配 model.20）、@预设。
特殊变体：
  {"name": "sens", "sensitivity": true}  对每个 block（/m/model.0/ ... /m/model.23/）单独做 FP16，
                                          用来找对角点误差最敏感的 block。

指标与 eval.py 相同（eval.Metrics：head / det 角点误差、漏检/多检），评估帧与校准帧错开；
输入尺寸取自 <work-dir>/0526_heads.onnx，可以不是 640x640（此时只有 det 指标）。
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

sys.path.insert(0, str(Path(__file__).resolve().parent))
import convert  # noqa: E402
import ne_rknn_common as C  # noqa: E402
from eval import SQUARE, Metrics, load_eval_frames, parse_crop, reference, reference_in  # noqa: E402


def build_variant(work: Path, cfg: Path):
    from rknn.api import RKNN

    rknn = RKNN(verbose=False)
    base = work / convert.CUT_NAME
    convert._check("hybrid_step2", rknn.hybrid_quantization_step2(
        model_input=f"{base}.model", data_input=f"{base}.data", model_quantization_cfg=str(cfg)))
    convert._check("init_runtime", rknn.init_runtime(target=None))
    return rknn


def evaluate(rknn, inputs, refs, ref_dets, size, refs_in):
    met = Metrics(size)
    for (fi, bgr, rgb), ref, dref, rin in zip(inputs, refs, ref_dets, refs_in):
        outs = rknn.inference(inputs=[rgb[None]], data_format="nhwc")
        outs = sorted(outs, key=lambda t: -t.shape[2])
        met.add(C.decode_heads(outs), ref, bgr, dref, rin)
    return met


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--work-dir", type=Path, required=True)
    ap.add_argument("--video", type=Path, required=True)
    ap.add_argument("--variants", type=Path, required=True)
    ap.add_argument("--frames", type=int, default=20)
    ap.add_argument("--out", type=Path, required=True, help="结果 JSONL（追加）")
    ap.add_argument("--crop-aspect", default=None, help="评估帧先居中裁成这个宽高比，例如 4:3")
    args = ap.parse_args()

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

    size = convert.model_input_wh(work)
    frames = load_eval_frames(args.video, args.frames, parse_crop(args.crop_aspect))
    inputs = [(i, bgr, C.letterbox(bgr, *size)) for i, bgr in frames]
    refs, ref_dets = reference(work, frames)
    refs_in = reference_in(work, inputs) if size != SQUARE else [None] * len(inputs)
    print(f"[search] {len(inputs)} eval frames, input {size[0]}x{size[1]}, crop {args.crop_aspect}, "
          f"{len(variants)} variants, {len(tensors)} tensors")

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
            met = evaluate(rknn, inputs, refs, ref_dets, size, refs_in)
            res = met.result()
        finally:
            rknn.release()
        n_conv16 = sum(1 for t in fp16 if t.endswith("/Conv_output_0"))
        rec = dict(name=v["name"], fp16_items=v.get("fp16", []), n_fp16_tensors=len(fp16),
                   conv_fp16=f"{n_conv16}/{n_conv}", frames=len(inputs),
                   seconds=round(time.time() - t0, 1), **res)
        print(f"{met.summary(v['name'])} | by stride {res['head_by_stride_mean']} "
              f"conv16 {rec['conv_fp16']} ({rec['seconds']} s)", flush=True)
        with args.out.open("a") as f:
            f.write(json.dumps(rec, ensure_ascii=False) + "\n")


if __name__ == "__main__":
    main()
