# 西安理工大学NEXT-E战队新自喵~

注意：自瞄核心部分与ROS2无关，原码可以通过修改cmake设置编译为GDExtension形式，ros2形式

## 构建

### 依赖

- CMake >= 3.22.1
- Ninja
- C++20 编译器

### Interactive configuration

Run the English build wizard (Python 3, no third-party packages):

```bash
./configure.py
# Numbered prompts for basic terminals:
./configure.py --plain
# Save and immediately run CMake configuration:
./configure.py --apply
```

The four steps select the detector backend, simulation / real vehicle (multi-select),
build type, and resource installation mode. Use Up/Down to move, Space to select,
Enter to continue, Left or `b` to go back, and `q` to cancel. Review before saving.
The next run restores your saved selections. In numbered mode, enter `1,2` to select both targets.

The wizard writes the ignored `CMakeUserPresets.json`, preserving unrelated presets.
It creates the `local-configured` configure/build preset without changing the shared presets:

```bash
cmake --preset local-configured
cmake --build --preset local-configured
# Run the exact cmake --install command printed by the wizard.
```

Each combination uses `build/configured/<combination>` and `install/configured/<combination>`.
The compilation database is inside that build directory. Existing `build/` presets remain usable.
Symlink/copy applies to resources; binaries keep their normal installation rules.
Real vehicle selection enables both serial and Hikvision drivers and uses `/opt/MVS`.
The wizard follows existing presets by using Clang and Ninja; required SDKs and libraries
must already be installed. TensorRT is currently an interface skeleton, not a working inference backend.
Saving does not build or install anything; `--apply` only runs CMake configuration.
To extend the menu, add choices or steps and their CMake variable mappings to `STEPS` in `configure.py`.

### 预设

预设按“适配器_加速引擎”命名，每个预设都显式设置全部项目配置项，不使用继承。

| 预设 | 用途 | 构建类型 |
|------|------|----------|
| `godot_sim_trt` | Godot 仿真 + TensorRT（NVIDIA） | Release |
| `godot_sim_ov` | Godot 仿真 + OpenVINO | Release |
| `godot_sim_default` | Godot 仿真 + 空检测后端 | Release |
| `reality_trt` | Reality 硬件 + TensorRT（NVIDIA） | Release |
| `reality_rknn` | Reality 硬件 + RKNN（RK3576 NPU） | Release |
| `reality_ov` | Reality 硬件 + OpenVINO | Release |
| `reality_default` | Reality 硬件 + 空检测后端 | Release |
| `all_trt` | Godot 和 Reality + TensorRT（NVIDIA） | Release |
| `all_ov` | Godot 和 Reality + OpenVINO | Release |
| `all_default` | Godot 和 Reality + 空检测后端 | Release |

所有预设共用项目下的 `build` 构建目录，安装目录统一为 `install`。
编译数据库固定为 `build/compile_commands.json`，切换预设后需重新配置。
所有预设均使用 Release、Clang（`clang` / `clang++`）和 Ninja，启用资源软链接安装；Reality 和 all 开启串口、
海康相机驱动，并显式设置 `MVS_SDK_ROOT=/opt/MVS`。

### 检测后端

- `_trt`：选择 `ne_detector_adl_trt`，面向 NVIDIA 平台；目前仍为接口骨架，暂未配置 TensorRT/CUDA 依赖。
- `_ov`：选择 `ne_detector_adl_ov`，需要 OpenVINO Runtime 和模型文件。
- `_rknn`：选择 `ne_detector_adl_rknn`，面向 RK3576 NPU；需要 rknpu2 运行时（`librknnrt.so`、`rknn_api.h`，
  版本与转换工具一致，目前为 2.3.0），由 `RKNN_API_ROOT` 指定（预设为 `/usr`），模型为 `0526.rknn`
  （640x480 输入、混合量化，板上双核约 11 ms/帧）。部署前请锁频，见 `ne_vision/backends/READEME.md`。
- `_default`：选择 `ne_detector_default`，不执行检测，适用于不安装推理引擎时的临时编译。

`default` 仍需要项目公共依赖；各适配器和驱动所需的依赖也需安装。
详见 [后端说明](ne_vision/backends/READEME.md)。

### 仿真构建

以空检测后端为例；需要 OpenVINO 时，将下面的 `godot_sim_default` 替换为 `godot_sim_ov`：

```bash
cmake --preset godot_sim_default
cmake --build --preset godot_sim_default
cmake --install build
```

### 硬件构建（Reality）

以空检测后端为例：

```bash
cmake --preset reality_default
cmake --build --preset reality_default
cmake --install build
```

也可运行脚本，省略参数时选择 `reality_default`：

```bash
./build_reality.sh
./build_reality.sh reality_ov
./build_reality.sh reality_rknn
```

同时构建两个适配器时，选择对应的 `all_trt`、`all_ov` 或 `all_default`。

### 可选模块

通过 CMake 选项手动开关（预设已配置好，一般无需手动设置）：

| 选项 | 说明 | 默认 |
|------|------|------|
| `DRIVER_ENABLE_NE_SERIAL_DRIVER` | 串口驱动 | OFF |
| `DRIVER_ENABLE_NE_HIK_DRIVER` | 海康相机驱动（需 MVS SDK） | OFF |
| `ADAPTER_ENABLE_NE_VISION_GD` | Godot Extension 适配器 | OFF |
| `ADAPTER_ENABLE_NE_VISION_REALITY` | Reality 硬件适配器 | OFF |

### 运行测试

```bash
source install/setup.sh
python3 nv.py run -h                      # 查看可运行目标
python3 nv.py run ut                      # 所有单测
python3 nv.py run mt_auto_aim_video_test  # 视频测试
```

视频测试：`p` 暂停，`Esc` 退出，其他键下一帧（注意：逐帧操作会影响 KF 状态）。

## 文档索引

- [目标预测与弹道补偿规划器 (ne_planner)](docs/ne_planner.md)
- [Sion 卡尔曼滤波追踪模型 (sion_model)](docs/sion_model.md)
- [PnP 优化与协方差矩阵 (pnp_optimize_and_cov)](docs/pnp_optimize_and_cov.md)
- [开发者备忘录 / Memo (memo)](docs/memo.md)

## 项目结构

- ne_vision 视觉主库
- ne_vision_sim 视觉godot仿真
- ne_vision_web 用网页来可视化或调参

---

## 已知逻辑问题（代码审查 2026-04-26）

### Critical

#### 1. 瞄准背面装甲板 — `ne_sion_model.cpp:128`

```cpp
// 错误：+ M_PI 导致选背面装甲
double yaw_diff = std::abs(math::WrapToPi(armor_yaw - gimbal_yaw + M_PI));
// 正确：
double yaw_diff = std::abs(math::WrapToPi(armor_yaw - gimbal_yaw));
```

预测阶段始终选背面装甲板，导致瞄准方向完全相反。

#### 6. 弹道全局状态数据竞争 — `ballistic_slove.cpp:4`

```cpp
Com_ps  g_com_ps;
Com_ps* Com_ptr_ = &g_com_ps;  // 全局可变状态，多线程下 UB
```

`ft`、`muzzle_v` 等字段被并发读写，函数不可重入。

---

### Medium

| 位置                       | 问题                                                |
| -------------------------- | --------------------------------------------------- |
| `ne_sion_model.cpp:386`    | 协方差更新用 `(I-KH)P` 而非 Joseph form，数值不稳定 |
| `ne_sion_model.cpp:410`    | 双装甲选择用欧氏距离而非马氏距离，近距离易关联错误  |
| `ne_sion_model.cpp:467`    | NIS 发散检测被注释掉，滤波器静默发散无法检测        |
| `ne_serial_driver.cpp:100` | `auto_aim_status_` 无锁写，数据竞争                 |
| `ne_channel.hpp:397`       | `Size()`/`Empty()` 无锁，非线程安全                 |
