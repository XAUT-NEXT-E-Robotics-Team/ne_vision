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

当前提交的 `0526.rknn` 是 **FP16 不量化版**（sha256 `40d59107…51107e`）。精度（rknn-toolkit2 仿真器，
test.mp4 中 60 帧、66 个检测，与 onnxruntime FP32 逐角点比较，640 输入坐标系）：

| 版本 | 平均 / p95 / 最大角点误差 (px) | 检测结果 |
| --- | --- | --- |
| 原始 FP16 ONNX（onnxruntime，近似 TRT FP16 精度，作参照） | 0.17 / 0.35 / 0.73 | 66/66 一致 |
| RKNN FP16 | 0.017 / 0.034 / 0.067 | 66/66 一致 |
| RKNN 混合量化（主干 INT8，检测头 FP16） | 0.72 / 1.59 / 4.87 | 多 1 个 |

混合量化没达到 < 0.5 px 的目标（neck 输出也保持 FP16、mmse 量化都没有改善），暂不使用。
**注意：以上是仿真器结果，还没有在板子上验证精度和速度。**
