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
cmake --preset reality_rknn            # RKNN_API_ROOT 默认 /usr；预设用 clang，板子上需要 apt install clang
cmake --preset reality_rknn -DRKNN_API_ROOT=<rknpu2>/runtime/Linux/librknn_api
```

- 依赖 rknpu2 运行时 `librknnrt.so` + `rknn_api.h`，版本要和转换模型的 rknn-toolkit2 一致（2.3.0）。
  板子上查看：`strings /usr/lib/librknnrt.so | grep -i "librknnrt version"`。
  可选 `librga`（`apt install librga-dev`），找到时才编译 RGA 预处理。
- 模型：`model/0526.rknn`，读取 `auto_aim.detector.adl.model_path` + `.rknn`。模型在 3 个检测头
  `/m/model.24/m.{0,1,2}/Conv` 处切开，锚框解码、NMS、坐标还原在 CPU 上用 FP32 完成
  （`ne_rknn_decode.cpp`，纯函数，单元测试见 `test/ne_rknn_decode_test.cpp`）。原因：坐标 (0-640) 和 logit
  混在同一个张量里，放在 NPU 上用 INT8/FP16 会损失角点精度。
- 每帧流程：letterbox + BGR->RGB 直接写进 NPU 输入内存（零拷贝，`/255` 由模型里的 `std=255` 完成）→
  `rknn_run` → NPU 原生 NC1HWC2 fp16 输出零拷贝，直接在原生布局上解码。输入尺寸从模型读取，
  640x640 和 640x480 等非正方形输入都支持。前后处理与 NX 上验证过的 TRT 后端一致
  （包括 NMS 用最大类别原始 logit 当分数这一潜在 bug，代码里有注释）。

可选参数（`auto_aim.detector.adl.rknn.*`）：

| 参数 | 取值 | 说明 |
| --- | --- | --- |
| `core_mask` | `auto`（默认）/ `0` / `1` / `0_1` / `all` | `auto` 只用一个核；`0_1` 双核最快，reality 配置里已设为 `0_1` |
| `preprocess` | `opencv`（默认）/ `rga` | RGA 不占 CPU，但每帧要注册源图，实测更慢（4.7 vs 3.4 ms），角点和 OpenCV 约差 0.4 px（原图） |
| `zero_copy_output` | `true`（默认）/ `false` | 零拷贝取输出 0.1 ms；`false` 用 `rknn_outputs_get`（1.8 ms）。模型输出不是 fp16 时自动回退 |

### 模型：640x480 输入，混合量化

1440x1080 相机是 4:3，letterbox 到 640x640 时上下有 80 行补边，所以模型输入直接用 1x3x480x640，
输出 3 个 NCHW 检测头 1x66x60x80 / 30x40 / 15x20。量化 w8a8（normal、per-channel），test.mp4 居中裁成 4:3 后
取 94 帧校准；3 个检测头、model.17 的 Concat + cv3、model.20/23 整块保持 FP16（`@head_c3_lite`，14/60 个卷积），
其余 INT8。sha256 `3e261c23…`，转换参数和全部 FP16 张量名见 `model/0526.rknn.json`。

在 rescue-rknn:2.3.0-arm64 镜像里转换和评估（`model/`、`video/` 指 `ne_vision/model`、`ne_vision/test/video`）：

```bash
sudo docker run --rm -v $PWD:/work -w /work rescue-rknn:2.3.0-arm64 \
    python -I tools/rknn/convert.py --onnx model/0526.onnx --video video/test.mp4 --work-dir out \
    --mode both --calib-count 100 --input-size 640x480 --crop-aspect 4:3 --fp16-layers @head_c3_lite
# out/0526_hybrid.rknn -> model/0526.rknn；out/0526_fp16.rknn 是不量化的 FP16 版，备用
sudo docker run --rm -v $PWD:/work -w /work rescue-rknn:2.3.0-arm64 \
    python -I tools/rknn/eval.py --onnx model/0526.onnx --video video/test.mp4 --work-dir out \
    --modes fp16 hybrid --crop-aspect 4:3 --save-inputs out/eval_inputs.npz
```

板上 NPU 精度用 `tools/rknn/board_eval.py` 检查，步骤见文件开头。

**精度**（60 帧，test.mp4 居中裁成 4:3；参考是 onnxruntime FP32 跑原始 640x640 letterbox。两边各自后处理、
按角点距离匹配，原图坐标的角点误差换算到 640 坐标系，门限平均 < 0.5 px）：

| 版本 | 角点误差 平均 / p95 / 最大 (px) | 检测 |
| --- | --- | --- |
| onnxruntime FP32，480 输入（不量化） | 0.113 / 0.294 / 0.90 | 漏 2 |
| RKNN FP16，480 输入，板子 NPU | 0.157 / 0.388 / 0.94 | 漏 2 |
| **`0526.rknn`，板子 NPU** | **0.261 / 0.500 / 1.39** | **漏 2（与 FP16 相同），多 0** |

漏掉的是同一块侧面装甲板，参考里的 obj 就在阈值附近；只把输入换成 480、不量化也会漏，与量化无关。

**速度**（板子锁频，1440x1080 输入，OpenCV 预处理 + 零拷贝输出，`ne_rknn_bench` 500 次平均，ms）：

| 模型 | 单核 Detect / rknn_run | 双核 `0_1` Detect / rknn_run |
| --- | --- | --- |
| 混合量化，640x640 | 15.15 / 11.56 | 12.50 / 8.95 |
| **`0526.rknn`（混合量化，640x480）** | **12.98 / 9.45** | **10.69 / 7.20** |

多轮测量之间约有 ±0.4 ms 的波动（双核 Detect 在 10.7–11.1 ms 之间）。第一版不量化的 FP16 640x640 模型单核 Detect 42.7 ms（当时未锁频、未用零拷贝输出）。
双核时 Detect 的组成：预处理约 3.35 ms（OpenCV 8 线程，只用 4 个大核时约 2.9 ms）、rknn_run 7.2 ms、
取输出 + 后处理约 0.15 ms。

**试过但没有采用**：kl_divergence / mmse 量化算法、per-layer 量化粒度、300/500 帧校准都比现在差或没有改善；
除检测头外全部 INT8 只快约 0.3 ms，但精度不达标；输入缩到 576x448 / 512x384 时不量化就已经超出误差门限；
RGA 预处理（见上表）。

### 部署

- **锁频**：板子默认 CPU / DDR / NPU 都是 ondemand，DDR 会在 1320/1968/2736 MHz 之间跳，同一模型的 rknn_run
  能差 30~50%。部署和测速前锁到最高频（需要 root，重启后恢复，部署时建议写进开机脚本）：

  ```bash
  echo performance | sudo tee /sys/class/devfreq/dmc/governor /sys/class/devfreq/27700000.npu/governor \
      /sys/devices/system/cpu/cpufreq/policy0/scaling_governor /sys/devices/system/cpu/cpufreq/policy4/scaling_governor
  ```

- **NPU 双核**：`core_mask: 0_1`（reality 配置已设置）。
- **绑大核（可选，需实车确认）**：整个进程用 `taskset -c 4-7` 绑到 4 个 A72 大核时，`ne_rknn_bench` 双核 Detect
  约 9.8–10.6 ms（不绑约 10.7–11.1 ms），预处理和 rknn_run 都会变快。只绑检测线程没有效果。实车上相机、跟踪、
  rerun 等线程也会挤在这 4 个核上，整体是否更快要在车上测。
- **测速**：`test/ne_rknn_bench`（只在找到 rknpu2 运行时时编译，不进 ctest），在板子上：

  ```bash
  cmake -S ne_vision/test -B build/tests -G Ninja -DCMAKE_BUILD_TYPE=Release && cmake --build build/tests
  ./build/tests/ne_rknn_bench --cores 0,0_1 --pre opencv --out zc --no-compare
  ```

  默认扫描 NPU 核 / 预处理 / 输出方式，最后对比 RGA 与 OpenCV 预处理的检测结果，参数见源码开头。
