# Rerun 启动

安装 Rerun Viewer 0.37.1 后运行（可从任意工作目录执行）：

```bash
bash tools/rerun_viewer/bringup.sh
```

默认监听 9876 端口，加载 `nv.rbl`，对应 `rerun_debug.name: nv`。

可选的 `nv_dual.rbl` 提供双视图布局：

- 左侧 3D 场景：原点 `/rerun_debug/imu`。
- 右侧图像与 3D box 投影：原点 `/rerun_debug/imu/camera/frame`，包含图像、2D 标注和 `/rerun_debug/imu/detected_armor3d`。

程序需发布 `imu/camera` 的 TF，以及 `imu/camera/frame` 的 Pinhole 和图像。
启动脚本只配置 Viewer，不启动视觉程序；启动后再连接视觉程序。

需要使用双视图蓝图时：

```bash
RBL_FILE_NAME=nv_dual.rbl bash tools/rerun_viewer/bringup.sh
```

`RERUN_BIN`、`RERUN_RENDERER`、`RERUN_PORT`、`RERUN_MEMORY_LIMIT`、`RERUN_SERVER_MEMORY_LIMIT` 可通过环境变量覆盖。
脚本后的参数会继续传给 Viewer。

修改双视图蓝图的应用 ID 或实体根路径时，使用匹配版本的 Python SDK 重新生成 `nv_dual.rbl`：

```bash
python3 -m pip install rerun-sdk==0.37.1
python3 tools/rerun_viewer/generate_blueprint.py --app-id nv --root /rerun_debug
```

日常启动使用已生成的蓝图，不依赖 Python SDK。

## Jetson 上 Viewer 卡顿

本机排查发现：通过 `/snap/bin/rerun` 启动时，Snap 的 Mesa runtime 使用了
`llvmpipe` 软件渲染；宿主 `vulkaninfo --summary` 则能识别 NVIDIA Tegra Orin。
直接执行 `/snap/rerun/current/rerun` 的独立离屏测试已确认使用 NVIDIA Vulkan。

`bringup.sh` 自动按安装方式选择启动路径，不依赖机器人型号：

- 普通原生安装、macOS 和其他非 Snap 环境：沿用正常启动方式，由 Rerun 选择渲染器。
- Linux 上默认入口为 Snap：先用 Snap 包内的二进制在宿主环境离屏测试 Vulkan，
  失败再测试 OpenGL。只有测试成功、生成截图且日志确认选中了集成或独立 GPU，
  才使用该启动路径；否则回退标准 Snap 启动。
- 缺少探测工具 `timeout` 或包内二进制：沿用标准启动。
- 显式设置 `RERUN_BIN`、`RERUN_RENDERER` 或 `WGPU_BACKEND`：优先尊重指定值，
  跳过自动探测。`RERUN_AUTO_GPU=0` 可关闭探测。

每个后端的探测最多等待 10 秒，超时后最多再等待 2 秒强制结束。
临时文件在探测后清理，使用独立端口，不影响已经运行的视觉程序。
探测成功的宿主运行方式不经过 Snap 的隔离和启动包装；每次启动重新验证，
避免 Snap 更新或换机器人后沿用失效结果。离屏测试只能确认 GPU 初始化与渲染，
桌面显示连接仍需由当前登录会话提供。

关闭旧 Viewer 后重新运行启动脚本，使新启动方式生效。已有视觉程序若未自动重连，
重新启动视觉程序。仅修改脚本不会改变正在运行的 Viewer。

可通过日志确认实际渲染器：

```bash
RUST_LOG=re_renderer=debug bash tools/rerun_viewer/bringup.sh
```

应看到 `Picked adapter` 中的 `NVIDIA Tegra Orin` 和 `backend: Vulkan`。
若出现 `llvmpipe` 或 `lavapipe`，仍在使用 CPU 软件渲染。
显式选择原生可执行文件的示例：

```bash
RERUN_BIN=/snap/rerun/current/rerun RERUN_RENDERER=vulkan bash tools/rerun_viewer/bringup.sh
```

当前 `NeRerunDebug` 的任务间隔为 50 ms，因此图像和调试数据最多约 20 Hz，
与检测器的运算帧率独立。1440×1080 BGR 原始图像每帧约 4.67 MB，20 Hz 时
仅像素就约 93 MB/s；512 MB 内存预算对应的原始图像历史只有约 5 秒量级，
实际还要计入其他数据和缓存。恢复硬件渲染后若仍有延迟，可先用单图像视图对比，
再考虑 JPEG 压缩或降低预览频率；JPEG 会增加编码与解码开销，需实测后选择。
当前图像和检测标注使用原始像素坐标，缩小图像时也需同步缩放相机内参与 2D 标注。

在 Viewer 设置中启用 “Show performance metrics”，对比显示 FPS、CPU frame time
和 live latency；详细诊断参见 [Rerun 官方性能指南](https://rerun.io/docs/howto/visualization/diagnose-performance)。
