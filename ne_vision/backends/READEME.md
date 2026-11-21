# 平台加速适配，外部采用统一接口，内部采用不同实现

## 目录
| 名字 | 方法 | 加速环境 | 备注 |
| --- | --- | --- | --- |
| ne_detector_adl_ov | All Deep Learning | OpenVINO | NJQ 老模型 |
| ne_detector_adl_trt | All Deep Learning | TensorRT / CUDA | 迁移中，暂未配置 TensorRT / CUDA 依赖 |
| ne_detector_adl_rknn | All Deep Learning | RKNN / RK3576 NPU | 模型在检测头处切开，解码在 CPU 上用 FP32 完成 |
| ne_detector_default | Default | NO | 什么都不干，用于让代码在任何地方都可以编译 |

默认选择 `ne_detector_default`，无需安装 OpenVINO 或提供模型文件。它不读取图像或参数，
每次 `Detect` 都清空输出并返回 `false`，因此不会发布 2D 检测结果或事件。
项目核心仍需要 OpenCV、Eigen、spdlog、yaml-cpp 和 Rerun 等公共依赖。

```bash
cmake --preset reality_default
cmake --build --preset reality_default
```

需要实际识别时，显式选择 OpenVINO 后端（需要 OpenVINO Runtime 和模型文件）：

```bash
cmake --preset reality_ov
```

已有构建目录会保留 CMake 缓存中的后端选项，切换时请显式传入
`-DNE_VISION_DETECTOR_BACKEND=ne_detector_default`。

## ne_detector_adl_rknn（RK3576）

```bash
cmake --preset reality_rknn            # RKNN_API_ROOT 默认 /usr
cmake --preset reality_rknn -DRKNN_API_ROOT=<rknpu2>/runtime/Linux/librknn_api
```

- 依赖 rknpu2 运行时 `librknnrt.so` + `rknn_api.h`，版本要和转换模型的 rknn-toolkit2 一致（2.3.0）。
  板子上查看：`strings /usr/lib/librknnrt.so | grep -i "librknnrt version"`
- 模型：`model/0526.rknn`，读取 `auto_aim.detector.adl.model_path` + `.rknn`。
  由 `tools/rknn/convert.py` 从 `0526.onnx` 生成：在 3 个检测头 `/m/model.24/m.{0,1,2}/Conv` 处切开，
  输出 3 个 NCHW `1x66xHxW`（H=80/40/20），锚框解码、NMS、坐标还原在 CPU 上用 FP32 完成
  （`ne_rknn_decode.cpp`，纯函数，单元测试见 `test/ne_rknn_decode_test.cpp`）。
  原因：坐标 (0-640) 和 logit 混在同一个张量里，放在 NPU 上用 INT8/FP16 会损失角点精度。
- 可选参数 `auto_aim.detector.adl.rknn.core_mask`：`auto`（默认）/ `0` / `1` / `0_1` / `all`。
- 输入：uint8 RGB NHWC 1x640x640x3，letterbox 补边 128，直接写进 `rknn_create_mem` 分配的内存（零拷贝），
  `/255` 由模型里的 `std=255` 完成。前后处理与 NX 上验证过的 TRT 后端一致
  （包括 NMS 用最大类别原始 logit 当分数这一潜在 bug，代码里有注释）。

### 当前模型：混合量化（检测头前的 C3 block 保持 FP16）

当前提交的 `0526.rknn` 是**混合量化版**（sha256 `5a9ef120…6c0569`，转换参数和全部 FP16 张量名见
`model/0526.rknn.json`）：权重/激活 w8a8（normal、per-channel），3 个检测头卷积 `/m/model.24/m.{0,1,2}`
和它们前面的 C3 block `model.17/20/23`（共 18/60 个卷积）保持 FP16，其余 42 个卷积 INT8。
在 rescue-rknn:2.3.0-arm64 镜像里生成（`model/`、`video/` 指 `ne_vision/model`、`ne_vision/test/video`）：

```bash
sudo docker run --rm -v $PWD:/work -w /work rescue-rknn:2.3.0-arm64 \
    python -I tools/rknn/convert.py --onnx model/0526.onnx --video video/test.mp4 \
    --work-dir out --mode both --calib-count 100 --fp16-layers @head_c3
# 生成 out/0526_hybrid.rknn（复制为 model/0526.rknn）和 out/0526_fp16.rknn（FP16 不量化版，备用）
sudo docker run --rm -v $PWD:/work -w /work rescue-rknn:2.3.0-arm64 \
    python -I tools/rknn/eval.py --onnx model/0526.onnx --video video/test.mp4 --work-dir out \
    --modes fp16 hybrid --save-inputs out/eval_inputs.npz
```

同样的参数重新生成的 `.rknn` 字节不完全相同（toolkit 每次写入的内容不同），但仿真器指标逐位一致。
`--fp16-layers @head_c3` 等价于 `--fp16-layers /m/model.17/ /m/model.20/ /m/model.23/`（以 `/` 结尾的项是前缀）。
板子上用真实 NPU 核对精度：把 `out/eval_inputs.npz`、`out/0526_fp32.onnx`、`tools/rknn/` 和模型拷过去，
运行 `python3 tools/rknn/board_eval.py --inputs eval_inputs.npz --onnx 0526_fp32.onnx --models 0526.rknn`。

**精度**（test.mp4 中 60 帧、66 个检测，与 onnxruntime FP32 逐角点比较，640 输入坐标系，门限：平均 < 0.5 px）：

| 版本 | 仿真器 平均 / p95 / 最大 (px) | 板子 NPU 平均 / p95 / 最大 (px) | 检测结果（仿真器） |
| --- | --- | --- | --- |
| 原始 FP16 ONNX（onnxruntime，近似 TRT FP16 精度，作参照） | 0.17 / 0.35 / 0.73 | — | 66/66 一致 |
| RKNN FP16（旧版 0526.rknn） | 0.017 / 0.034 / 0.067 | 0.126 / 0.268 / 0.623 | 66/66 一致 |
| **RKNN 混合量化（当前）** | **0.154 / 0.323 / 0.610** | **0.223 / 0.475 / 0.790** | **66/66 一致**，颜色/类别全对 |

仿真器的 FP16 比真实 NPU 准得多，混合量化在板子上也比仿真器差约 0.07 px，所以最终以板子上的结果为准。

**速度**（ROCK 4D，librknnrt 2.3.0，NPU 950 MHz，1440x1080 输入，`ne_rknn_bench`，500 次迭代的平均值）：

| 版本 | core_mask | rknn_run (ms) | Detect() 端到端 (ms) | FPS |
| --- | --- | --- | --- | --- |
| FP16 | 0 | 37.4 | 42.7 | 23.4 |
| FP16 | 0_1 | 33.3 | 38.6 | 25.9 |
| **混合量化（当前）** | 0 | **13.0** | **18.1** | **55** |
| **混合量化（当前）** | 0_1 | **10.5** | **14.3** | **70** |

单核 rknn_run 快 2.9 倍。预处理（3.6 ms）和 outputs_get（1.8 ms，FP16 转 FP32）不变，成了剩下的主要 CPU 开销。

### 量化方案搜索记录（2026-11-21）

用 `tools/rknn/quant_search.py` 搜索：只做一次校准（hybrid step1），之后每个变体只换 FP16 层列表、重做 step2，
直接在仿真器上算 eval.py 的指标（每个变体约 30 秒）。下表都是仿真器上 60 帧的结果，
"FP16 层"为"无"的行就是之前的混合量化方案（只有检测头 FP16）。校准帧数指 `--calib-count`，
从 test.mp4（1031 帧）均匀抽取，并去掉与评估帧重合的帧（100 → 94）。

| 量化算法 / 粒度 / 校准帧数 | FP16 层（除检测头外） | 平均 / p95 / 最大 (px) | 检测（参考 66 个） |
| --- | --- | --- | --- |
| normal / channel / 100 | 无 | 0.733 / 1.64 / 4.88 | 66 |
| normal / **layer** / 100 | 无 | 3.35 / 10.4 / 15.3 | 多 59 个 |
| **kl_divergence** / channel / 100 | 无 | 0.856 / 1.77 / 5.35 | 漏 1 个 |
| **mmse** / channel / 100（之前的结果） | 无 | 0.756 / 1.61 / 3.44 | 漏 1 个、多 1 个 |
| normal / channel / **300** | 无 | 0.727 / 1.63 / 4.83 | 66 |
| normal / channel / **500** | 无 | 0.725 / 1.60 / 4.98 | 66 |
| normal / channel / 100（之前的结果） | 3 个 neck 输出的激活（`--fp16-neck`，cv3 卷积本身仍是 INT8） | 0.997 / 2.15 / 6.27 | 多 1 个 |
| normal / channel / 100 | 单独一个 block 0~16、18、19、21、22 | 0.71 ~ 0.73 | |
| normal / channel / 100 | 单独 block 17 / 20 / 23 | 0.434 / 0.458 / 0.706 | 对应 stride 8/16/32 头的误差分别降到 0.15/0.17/0.32 |
| normal / channel / 100 | 17/20/23 的 Concat + cv3（6 个卷积） | 0.317 / 0.656 / 1.81 | 66 |
| normal / channel / 100 | 17/20/23 的 cv2、m.0/cv2、Concat、cv3（12 个卷积） | 0.168 / 0.345 / 0.69 | 66 |
| **normal / channel / 100** | **17/20/23 整个 block（15 个卷积）** | **0.154 / 0.323 / 0.61** | **66** |
| normal / layer / 100 | 17/20/23 整个 block | 0.420 / 0.735 / 1.15 | 66 |
| kl_divergence / channel / 100 | 17/20/23 整个 block | 0.478 / 0.946 / 1.71 | 漏 2 个 |
| normal / channel / 300 | 17/20/23 整个 block | 0.169 / 0.343 / 0.50 | 66 |
| normal / channel / 500 | 17/20/23 整个 block | 0.165 / 0.340 / 0.68 | 66 |

结论：
- 误差不是均匀分布在整个网络里，几乎全部来自检测头正前面那个 C3 block 的 INT8 激活：
  坐标 = 输出值 × 锚框尺寸（最大 373），这里的量化误差被直接放大。单独把其他任何一个 block 改成 FP16 都几乎没有效果。
- 换量化算法（kl_divergence、mmse）或改用 layer 粒度都更差；校准帧从 100 增加到 300、500 帧也没有改善
  （只有 test.mp4 一个视频，校准帧已自动避开评估帧）。
- 板子上 4 个候选的速度和精度（单核，交替各测 2~3 轮）：

  | FP16 层（除检测头外） | rknn_run (ms) | Detect() (ms) | 板子 NPU 平均 / 最大角点误差 (px) |
  | --- | --- | --- | --- |
  | 无（之前的混合量化） | 12.6 ~ 13.1 | 18.0 ~ 18.5 | 0.729 / 4.14 ✗ |
  | Concat + cv3 | 13.1 ~ 13.4 | 19.0 ~ 20.2 | 0.347 / 2.13 |
  | cv2、m.0/cv2、Concat、cv3 | 14.0 ~ 14.4 | 20.1 ~ 20.5 | 0.235 / 1.04 |
  | **整个 block（当前）** | **12.9 ~ 13.1** | **17.5 ~ 18.8** | **0.223 / 0.79** |

  INT8 层最多的 "Concat + cv3" 方案虽然达标，但 stride 32 头误差 0.9 px、最大 2.1 px，余量小，而且没有更快：
  block 内一半 INT8、一半 FP16 会多出数据类型转换，整块 FP16 只在 block 入口转一次，与全 INT8 主干同速。所以选了整块 FP16。
- 风险：校准和评估都只用了 test.mp4（同一场景），换了光照或场地后建议用新视频再跑一次
  `eval.py` / `board_eval.py` 核对，必要时用 `--calib-count` 和新视频重新校准。
