#!/usr/bin/env python3
"""把 ne_vision 的 0526.onnx 在 3 个检测头处切开，转换成 RK3576 的 RKNN 模型。

两种模式（--mode）：
  fp16    不量化，全部 FP16，作为精度基准
  hybrid  混合量化：主干 INT8（w8a8），3 个检测头卷积保持 FP16，
          --fp16-layers 指定的层（或整个 block）也保持 FP16

解码（锚框、网格）不放在网络里，由 C++ 后端用 FP32 完成：坐标 (0-640) 和 logit
混在同一个张量里，INT8/FP16 都会损失角点精度。

需要 rknn-toolkit2 2.3.0（Linux），推荐在 rescue-rknn:2.3.0-arm64 镜像里运行。
当前提交的 model/0526.rknn（混合量化，检测头前的 C3 block 保持 FP16）：
  sudo docker run --rm -v $PWD:/work -w /work rescue-rknn:2.3.0-arm64 \
      python -I tools/rknn/convert.py --onnx model/0526.onnx --video video/test.mp4 \
      --work-dir out --mode both --calib-count 100 --fp16-layers @head_c3
  然后把 out/0526_hybrid.rknn 复制为 model/0526.rknn。
model/0526_480.rknn（640x480 输入，给 4:3 的 1440x1080 相机用，没有补边）：
  ... convert.py --onnx model/0526.onnx --video video/test.mp4 --work-dir out480 --mode both \
      --calib-count 100 --input-size 640x480 --crop-aspect 4:3 --fp16-layers @head_c3_lite
"""
from __future__ import annotations

import argparse
import hashlib
import importlib.metadata
import json
import os
import re
import shutil
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ne_rknn_common as C  # noqa: E402

TOOLKIT_VERSION = "2.3.0"
TARGET = "rk3576"
CUT_NAME = "0526_heads"


def sha256(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


# --------------------------------------------------------------------------- #
# ONNX 检查与切头
# --------------------------------------------------------------------------- #
def verify_decode_constants(onnx_path: Path) -> dict:
    """核对 ONNX 尾部的线性解码常数，确认与 C++ / ne_rknn_common.HEADS 一致。"""
    import onnx
    from onnx import numpy_helper

    model = onnx.load(str(onnx_path))
    g = model.graph
    if [d.dim_value for d in g.input[0].type.tensor_type.shape.dim] != [1, 3, 640, 640]:
        raise ValueError("expect input images 1x3x640x640")
    if [d.dim_value for d in g.output[0].type.tensor_type.shape.dim] != [1, 25200, 22]:
        raise ValueError("expect output 1x25200x22")
    consts = {i.name: numpy_helper.to_array(i) for i in g.initializer}
    for n in g.node:
        if n.op_type == "Constant":
            consts[n.output[0]] = numpy_helper.to_array(n.attribute[0].t)
    by_input = {}
    for n in g.node:
        for x in n.input:
            by_input.setdefault(x, []).append(n)

    def only_consumer(tensor, op):
        nodes = by_input.get(tensor, [])
        if len(nodes) != 1 or nodes[0].op_type != op:
            raise ValueError(f"{tensor}: expect single {op} consumer, got "
                             f"{[x.op_type for x in nodes]}")
        return nodes[0]

    for (stride, anchors), name in zip(C.HEADS, C.HEAD_OUTPUT_NAMES):
        h = w = C.INPUT_SIZE // stride
        reshape = only_consumer(name, "Reshape")
        if consts[reshape.input[1]].tolist() != [1, 3, 22, h, w]:
            raise ValueError(f"{name}: unexpected reshape {consts[reshape.input[1]]}")
        tr = only_consumer(reshape.output[0], "Transpose")
        perm = [a.ints for a in tr.attribute if a.name == "perm"][0]
        if list(perm) != [0, 1, 3, 4, 2]:
            raise ValueError(f"{name}: unexpected perm {perm}")
        cast = only_consumer(tr.output[0], "Cast")
        mul = only_consumer(cast.output[0], "Mul")
        add = only_consumer(mul.output[0], "Add")
        m = consts[mul.input[1]].reshape(3, 22).astype(np.float64)
        a = consts[add.input[1]].reshape(h, w, 22).astype(np.float64)
        exp_m = np.ones((3, 22))
        exp_m[:, 0:8:2] = np.asarray(anchors[0::2])[:, None]
        exp_m[:, 1:8:2] = np.asarray(anchors[1::2])[:, None]
        exp_a = np.zeros((h, w, 22))
        exp_a[..., 0:8:2] = (np.arange(w) * stride)[None, :, None]
        exp_a[..., 1:8:2] = (np.arange(h) * stride)[:, None, None]
        if not np.array_equal(m, exp_m):
            raise ValueError(f"{name}: anchor multiplier mismatch")
        if not np.array_equal(a, exp_a):
            raise ValueError(f"{name}: grid offset mismatch (expect grid*stride, no 0.5)")
    return {"onnx_opset": model.opset_import[0].version,
            "heads": [{"name": n, "stride": s, "anchors": list(a)}
                      for (s, a), n in zip(C.HEADS, C.HEAD_OUTPUT_NAMES)]}


def to_fp32(onnx_path: Path, out_path: Path) -> Path:
    """0526.onnx 是 FP16 模型（输入、权重、中间张量都是 float16，检测头之后才 Cast 成 FP32）。
    转成等价的 FP32 图：FP16 权重在 FP32 里可以精确表示，所以这是“理想模型”，
    既用作 onnxruntime 的参考，也作为 RKNN 的输入（toolkit 自己也会做同样的转换）。"""
    import onnx
    from onnx import numpy_helper

    T = onnx.TensorProto
    model = onnx.load(str(onnx_path))
    g = model.graph
    for i, init in enumerate(g.initializer):
        if init.data_type == T.FLOAT16:
            arr = numpy_helper.to_array(init).astype(np.float32)
            g.initializer[i].CopyFrom(numpy_helper.from_array(arr, init.name))
    for n in g.node:
        for a in n.attribute:
            if n.op_type == "Cast" and a.name == "to" and a.i == T.FLOAT16:
                a.i = T.FLOAT
            if a.type == onnx.AttributeProto.TENSOR and a.t.data_type == T.FLOAT16:
                a.t.CopyFrom(numpy_helper.from_array(
                    numpy_helper.to_array(a.t).astype(np.float32), a.t.name))
    for v in list(g.input) + list(g.output) + list(g.value_info):
        if v.type.tensor_type.elem_type == T.FLOAT16:
            v.type.tensor_type.elem_type = T.FLOAT
    onnx.checker.check_model(model)
    onnx.save(model, str(out_path))
    return out_path


def cut_heads(onnx_path: Path, out_path: Path) -> Path:
    import onnx.utils

    onnx.utils.extract_model(str(onnx_path), str(out_path), ["images"], C.HEAD_OUTPUT_NAMES)
    return out_path


def set_input_size(cut: Path, out_path: Path, w: int, h: int) -> Path:
    """把切头模型的输入改成 1x3xHxW（全卷积 + 按 scales 的 Resize，可以直接改），
    清掉旧的中间形状标注，重新推导形状并核对 3 个检测头 1x66x(H/s)x(W/s)。"""
    import onnx

    if w % 32 or h % 32:
        raise ValueError(f"input {w}x{h}: W and H must be multiples of 32 (max stride)")
    model = onnx.load(str(cut))
    g = model.graph
    dims = g.input[0].type.tensor_type.shape.dim
    dims[2].dim_value, dims[3].dim_value = h, w
    del g.value_info[:]
    for o, (stride, _) in zip(g.output, C.HEADS):
        od = o.type.tensor_type.shape.dim
        od[2].dim_value, od[3].dim_value = h // stride, w // stride
    for n in g.node:
        if n.op_type in ("Reshape", "Slice", "Expand", "Tile"):
            raise ValueError(f"{n.name}: {n.op_type} may depend on the input size")
        if n.op_type == "Resize" and (len(n.input) < 3 or not n.input[2] or len(n.input) > 3):
            raise ValueError(f"{n.name}: Resize must use scales, not sizes")
    if [o.name for o in g.output] != C.HEAD_OUTPUT_NAMES:
        raise ValueError(f"unexpected outputs {[o.name for o in g.output]}")
    # strict_mode：推导出的检测头形状与上面写入的不一致时直接报错
    model = onnx.shape_inference.infer_shapes(model, strict_mode=True)
    onnx.checker.check_model(model)
    onnx.save(model, str(out_path))
    return out_path


def parse_size(text: str):
    """"640x480" -> (640, 480)，即 W x H。两边都必须是 32 的倍数（最大 stride）。"""
    w, h = (int(v) for v in text.lower().split("x"))
    if w % 32 or h % 32:
        raise ValueError(f"input size {text}: W and H must be multiples of 32")
    return w, h


def model_input_wh(work: Path):
    """读 <work>/0526_heads.onnx 的输入尺寸，返回 (W, H)。"""
    import onnx

    dims = onnx.load(str(Path(work) / f"{CUT_NAME}.onnx")).graph.input[0].type.tensor_type.shape.dim
    return dims[3].dim_value, dims[2].dim_value


def check_cut_with_ort(full: Path, cut: Path, frames) -> float:
    """onnxruntime：切头模型 + Python 解码 应与原模型 output 完全一致（FP32）。"""
    import onnxruntime as ort

    so = ort.SessionOptions()
    so.intra_op_num_threads = 4
    s_full = ort.InferenceSession(str(full), so, providers=["CPUExecutionProvider"])
    s_cut = ort.InferenceSession(str(cut), so, providers=["CPUExecutionProvider"])
    worst = 0.0
    for _, bgr in frames:
        x = C.to_onnx_input(C.letterbox(bgr))
        ref = s_full.run(None, {"images": x})[0][0]
        rows = C.decode_heads(s_cut.run(C.HEAD_OUTPUT_NAMES, {"images": x}))
        worst = max(worst, float(np.max(np.abs(rows - ref))))
    return worst


# --------------------------------------------------------------------------- #
# 校准集
# --------------------------------------------------------------------------- #
def calib_indices(n_frames: int, count: int, offset: int = 0):
    """均匀抽帧；eval.py 用 offset 错开，保证评估帧不在校准集里。"""
    step = max(1, n_frames // count)
    return [i for i in range(offset, n_frames, step)][:count]


def eval_indices(n_frames: int, count: int = 60):
    """eval.py / quant_search.py 的评估帧：均匀抽帧，偏移半个步长。"""
    step = max(1, n_frames // count)
    return calib_indices(n_frames, count, offset=step // 2)


def build_dataset(video: Path, work: Path, count: int, size=(C.INPUT_SIZE, C.INPUT_SIZE),
                  crop=None) -> Path:
    calib_dir = work / "calib"
    if calib_dir.exists():
        shutil.rmtree(calib_dir)
    calib_dir.mkdir(parents=True)
    n = C.video_frame_count(video)
    # 校准帧较多时（步长小于评估步长）会和评估帧重合，去掉重合的帧
    held_out = set(eval_indices(n))
    idx = [i for i in calib_indices(n, count) if i not in held_out]
    lines = []
    for i, bgr in C.read_frames(video, idx):
        p = calib_dir / f"{i:05d}.npy"
        # toolkit 要求 npy 为 NCHW；内容是 letterbox 后的 uint8 RGB，归一化由 mean/std 完成
        np.save(p, C.letterbox(C.crop_aspect(bgr, crop), *size).transpose(2, 0, 1)[None])
        lines.append(str(p.resolve()))
    ds = work / "dataset.txt"
    ds.write_text("\n".join(lines) + "\n")
    print(f"[calib] {len(lines)} frames from {video.name} -> {ds}")
    return ds


# --------------------------------------------------------------------------- #
# RKNN 构建
# --------------------------------------------------------------------------- #
# 检测头卷积的输入（neck 最后 3 个 C3 的输出）。坐标 = raw * anchor（最大 373），
# 这里的 INT8 量化误差会被放大成几个像素，--fp16-neck 时也保持 FP16。
NECK_OUTPUT_NAMES = [f"/m/model.{i}/cv3/act/Mul_output_0" for i in (17, 20, 23)]


# 推荐的混合量化 FP16 层（tools/rknn/quant_search.py 搜出来的，见 backends/READEME.md）
# head_c3：3 个检测头前面的 C3 block（model.17/20/23）整块 FP16。角点误差几乎全部来自这里
#          （单独把 model.17 改 FP16，stride 8 头误差 0.58 -> 0.15 px），整块改比只改部分层还快
#          （block 内不再来回转换 INT8/FP16），板子上与全 INT8 主干同速。
# head_c3_lite：640x480 版用。model.17（stride 8，80x60，最贵）只把 Concat + cv3 留 FP16，
#          model.20/23 整块 FP16。板上双核 rknn_run 比 head_c3 快约 0.2 ms，精度略差（见 README）。
FP16_PRESETS = {
    "neck": NECK_OUTPUT_NAMES,
    "head_c3": [f"/m/model.{i}/" for i in (17, 20, 23)],
    "head_c3_lite": ["/m/model.17/Concat_output_0", "/m/model.17/cv3/", "/m/model.20/", "/m/model.23/"],
}


def cfg_tensors(cfg_text: str):
    """quantization.cfg 里 quantize_parameters 下的张量名（按图的顺序）。"""
    body = cfg_text.split("quantize_parameters:\n", 1)[1]
    return re.findall(r"^    (\S.*):\n", body, flags=re.M)


def expand_layers(items, tensors):
    """以 "/" 结尾的项是前缀（"/m/model.2/" 展开为 block 2 的全部张量，不会匹配 model.20），
    "@name" 是 FP16_PRESETS 里的预设，其余必须是完整张量名。保持顺序、去重。"""
    out = []
    for it in items:
        if it.startswith("@"):
            hits = expand_layers(FP16_PRESETS[it[1:]], tensors)
        elif it.endswith("/"):
            hits = [t for t in tensors if t.startswith(it)]
        else:
            hits = [it] if it in tensors else []
        if not hits:
            raise ValueError(f"no tensor in quantization.cfg matches {it!r}")
        out += [h for h in hits if h not in out]
    return out


def write_custom_cfg(src_text: str, fp16_layers, dst: Path):
    """把 custom_quantize_layers 换成 fp16_layers（完整张量名），其余量化参数原样保留。"""
    body = src_text.split("quantize_parameters:\n", 1)[1]
    custom = "custom_quantize_layers:\n" + "".join(f"    {n}: float16\n" for n in fp16_layers)
    Path(dst).write_text(custom + "quantize_parameters:\n" + body)


def rknn_config(rknn, quantize: bool, quant_algo: str = "normal", quant_method: str = "channel"):
    kwargs = dict(target_platform=TARGET,
                  mean_values=[[0, 0, 0]], std_values=[[255, 255, 255]],
                  float_dtype="float16")
    if quantize:
        kwargs.update(quantized_dtype="w8a8", quantized_algorithm=quant_algo,
                      quantized_method=quant_method)
    _check("config", rknn.config(**kwargs))


def _check(stage, ret):
    if ret != 0:
        raise RuntimeError(f"RKNN {stage} failed: {ret}")


def build_fp16(cut: Path, verbose=False):
    """返回已 build 的 RKNN 对象（可直接 export 或 init_runtime 仿真）。"""
    from rknn.api import RKNN

    rknn = RKNN(verbose=verbose)
    rknn_config(rknn, quantize=False)
    _check("load_onnx", rknn.load_onnx(model=str(cut)))
    _check("build", rknn.build(do_quantization=False))
    return rknn


def hybrid_step1(cut: Path, dataset: Path, work: Path, fp16_layers, quant_algo="normal",
                 quant_method="channel"):
    """生成 <work>/0526_heads.{model,data,quantization.cfg}，并把 fp16_layers（可含前缀/预设，
    见 expand_layers）改为 FP16。返回 (cfg 路径, 展开后的完整张量名列表)。"""
    from rknn.api import RKNN

    rknn = RKNN(verbose=False)
    cwd = os.getcwd()
    try:
        rknn_config(rknn, quantize=True, quant_algo=quant_algo, quant_method=quant_method)
        _check("load_onnx", rknn.load_onnx(model=str(cut)))
        os.chdir(work)  # step1 把中间文件写到当前目录
        _check("hybrid_step1", rknn.hybrid_quantization_step1(
            dataset=str(dataset), proposal=False))
    finally:
        os.chdir(cwd)
        rknn.release()
    cfg = work / f"{CUT_NAME}.quantization.cfg"
    text = cfg.read_text()
    head = "custom_quantize_layers: {}\n"
    if not text.startswith(head):
        raise RuntimeError(f"unexpected cfg header in {cfg}")
    layers = expand_layers(fp16_layers, cfg_tensors(text))
    write_custom_cfg(text, layers, cfg)
    return cfg, layers


def build_hybrid(work: Path, verbose=False):
    """用 step1 的产物做 step2，返回已 build 的 RKNN 对象。"""
    from rknn.api import RKNN

    rknn = RKNN(verbose=verbose)
    base = work / CUT_NAME
    _check("hybrid_step2", rknn.hybrid_quantization_step2(
        model_input=f"{base}.model", data_input=f"{base}.data",
        model_quantization_cfg=f"{base}.quantization.cfg"))
    return rknn


def export(rknn, out: Path, manifest: dict):
    out.parent.mkdir(parents=True, exist_ok=True)
    _check("export_rknn", rknn.export_rknn(str(out)))
    if not out.is_file() or out.stat().st_size == 0:
        raise RuntimeError(f"export produced no file: {out}")
    manifest = dict(manifest, rknn=out.name, rknn_sha256=sha256(out),
                    rknn_bytes=out.stat().st_size)
    Path(str(out) + ".json").write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + "\n")
    print(f"[export] {out} ({out.stat().st_size} bytes)")
    return manifest


def prepare(onnx_path: Path, video: Path, work: Path, calib_count: int,
            size=(C.INPUT_SIZE, C.INPUT_SIZE)):
    """检查常数、切头、用 onnxruntime 验证解码，必要时改输入尺寸。返回 (cut_path, info)。
    <work>/0526_fp32.onnx 始终是 640x640 的完整模型（精度评估的参考端）。"""
    work.mkdir(parents=True, exist_ok=True)
    info = verify_decode_constants(onnx_path)
    print("[onnx] decode constants verified:", json.dumps(info["heads"]))
    fp32 = to_fp32(onnx_path, work / "0526_fp32.onnx")
    square = size == (C.INPUT_SIZE, C.INPUT_SIZE)
    cut640 = cut_heads(fp32, work / (f"{CUT_NAME}.onnx" if square else f"{CUT_NAME}_640.onnx"))
    frames = C.read_frames(video, calib_indices(C.video_frame_count(video), 8, offset=3))
    err = check_cut_with_ort(fp32, cut640, frames)
    print(f"[onnx] cut + python decode vs full output, max abs diff = {err:.3e}")
    if err > 1e-3:
        raise RuntimeError("python decode does not reproduce the ONNX output")
    cut = cut640 if square else set_input_size(cut640, work / f"{CUT_NAME}.onnx", *size)
    if not square:
        print(f"[onnx] input resized to 1x3x{size[1]}x{size[0]} -> {cut}")
    info.update(cut_decode_max_abs_diff=err, source_onnx=onnx_path.name,
                source_sha256=sha256(onnx_path), calib_frames=calib_count,
                calib_video=video.name)
    return cut, info


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--onnx", type=Path, required=True)
    ap.add_argument("--video", type=Path, required=True, help="校准用视频（ne_vision/test/video/test.mp4）")
    ap.add_argument("--work-dir", type=Path, default=Path("out"))
    ap.add_argument("--mode", choices=["fp16", "hybrid", "both"], default="both")
    ap.add_argument("--calib-count", type=int, default=100,
                    help="校准帧数，从视频里均匀抽取（test.mp4 约 1000 帧）")
    ap.add_argument("--quant-algo", choices=["normal", "kl_divergence", "mmse"], default="normal",
                    help="hybrid 模式的量化算法（mmse 最慢但通常更准）")
    ap.add_argument("--quant-method", choices=["channel", "layer"], default="channel",
                    help="hybrid 模式的权重量化粒度")
    ap.add_argument("--fp16-neck", action="store_true",
                    help="hybrid 模式下检测头的输入层（neck 输出）也保持 FP16（等同 --fp16-layers @neck）")
    ap.add_argument("--fp16-layers", nargs="*", default=[],
                    help="hybrid 模式下额外保持 FP16 的张量：完整张量名、以 / 结尾的前缀"
                         "（如 /m/model.17/cv3/ 或整个 block /m/model.2/）、或 @预设名")
    ap.add_argument("--input-size", default="640x640",
                    help="模型输入 WxH，默认 640x640；4:3 相机（1440x1080）用 640x480，没有补边")
    ap.add_argument("--crop-aspect", default=None,
                    help="校准帧先居中裁成这个宽高比，例如 4:3（test.mp4 是 16:9，裁成 4:3 模拟实车相机）")
    ap.add_argument("--verbose", action="store_true", help="打印 RKNN 构建日志（可看每层数据类型）")
    args = ap.parse_args()
    size = parse_size(args.input_size)
    crop = tuple(int(v) for v in args.crop_aspect.split(":")) if args.crop_aspect else None

    version = importlib.metadata.version("rknn-toolkit2")
    if version != TOOLKIT_VERSION:
        ap.error(f"need rknn-toolkit2 {TOOLKIT_VERSION} (board runtime), found {version}")

    work = args.work_dir.resolve()
    cut, info = prepare(args.onnx.resolve(), args.video.resolve(), work, args.calib_count, size)
    w, h = size
    base_manifest = dict(info, target_platform=TARGET, toolkit_version=version,
                         input={"name": "images",
                                "runtime": f"uint8 RGB NHWC 1x{h}x{w}x3, letterbox pad 128",
                                "width": w, "height": h,
                                "mean": [0, 0, 0], "std": [255, 255, 255]},
                         outputs=[{"name": n, "shape": [1, 66, h // s, w // s], "stride": s}
                                  for (s, _), n in zip(C.HEADS, C.HEAD_OUTPUT_NAMES)],
                         board_verified=False)

    if args.mode in ("fp16", "both"):
        rknn = build_fp16(cut, args.verbose)
        try:
            export(rknn, work / "0526_fp16.rknn", dict(base_manifest, mode="fp16", do_quantization=False))
        finally:
            rknn.release()

    if args.mode in ("hybrid", "both"):
        dataset = build_dataset(args.video.resolve(), work, args.calib_count, size, crop)
        fp16_req = (C.HEAD_OUTPUT_NAMES + (["@neck"] if args.fp16_neck else [])
                    + list(args.fp16_layers))
        _, fp16_layers = hybrid_step1(cut, dataset, work, fp16_req, args.quant_algo,
                                      args.quant_method)
        rknn = build_hybrid(work, args.verbose)
        try:
            export(rknn, work / "0526_hybrid.rknn",
                   dict(base_manifest, mode="hybrid", do_quantization=True,
                        calib_frames_used=len(dataset.read_text().split()),
                        calib_crop_aspect=args.crop_aspect,
                        quantized_dtype="w8a8", quantized_method=args.quant_method,
                        quantized_algorithm=args.quant_algo, float16_layers_args=fp16_req,
                        float16_layers=fp16_layers))
        finally:
            rknn.release()


if __name__ == "__main__":
    main()
