# 平台加速适配，外部采用统一接口，内部采用不同实现

## 目录
| 名字 | 方法 | 加速环境 | 备注 |
| --- | --- | --- | --- |
| ne_detector_adl_ov | All Deep Learning | OpenVINO | NJQ 老模型 |
| ne_detector_adl_trt | All Deep Learning | TensorRT / CUDA | 迁移中，暂未配置 TensorRT / CUDA 依赖 |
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
