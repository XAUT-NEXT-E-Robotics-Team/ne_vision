# NE Vision 网页调试器

一个用户运行一个守护进程。它直接监听 `0.0.0.0:9527`，同时提供静态网页、进程管理、配置、录制、回放和系统指标。视觉进程退出后网页仍能访问。无需导航系统或反向代理。

## 开发机快速启动

从仓库根目录执行。推荐 Python 3.10+ 和 Node 22.12+。

```bash
cd web
python3 -m venv .venv
.venv/bin/python -m pip install -r daemon/requirements.txt
(cd frontend && npm ci && npm run build)
./start.sh
```

浏览器打开 `http://127.0.0.1:9527`，其他设备使用守护机局域网 IP。首次运行在守护机生成权限为 0600 的 `~/.config/ne-vision/token`。可用 `cat ~/.config/ne-vision/token` 在本机查看，也可在启动时设置环境变量 `NV_WEB_TOKEN`。令牌授予配置文件写入和进程管理权限，网页使用明文 HTTP，仅限可信网络。单机调试可将 host 设为 127.0.0.1。仅静态资源和只读 `GET /api/health` 公开。

无相机演示时，保持网页服务运行，在另一个终端进入 web 执行以下命令。

```bash
.venv/bin/python -m daemon.mock_producer
```

模拟器发送灰底原图和独立几何数据。按 Ctrl+C 停止。外部进程接入时只允许观察和录制，守护进程只向自己拉起的进程组发信号。网页默认不自动运行实机程序。手动停止先发 SIGTERM，等待 5 秒后仍未退出才发 SIGKILL。auto_restart 仅对异常退出生效，重试间隔 3 秒。

## 部署到 Linux x86_64 或 Jetson Orin NX / Nano

1. 在目标机按主项目说明准备编译器、OpenCV、Eigen、spdlog、相机 SDK 和对应推理后端。新增 C++ 依赖为 nlohmann_json 3.7+，Ubuntu 包为 `nlohmann-json3-dev`，Homebrew 包为 `nlohmann-json`。使用仓库原有构建方式，例如已配置的 x86 OpenVINO 环境用 `./build_reality.sh reality_ov`，Jetson TensorRT 环境用 `./build_reality.sh reality_trt`。该脚本会更新 install 目录，部署前备份现场配置。
2. 在开发机编译前端，连同 `web/frontend/dist/` 一并复制到目标仓库相同位置。dist 不纳入 Git。只在目标机创建 Python 虚拟环境并安装 requirements，目标机无需 Node。不要复制其他架构的虚拟环境。Linux 缺少 psutil 时可用 /proc，macOS 需安装 psutil。GPU 读取 Jetson sysfs 或 nvidia-smi，温度读取 thermal zones，不可用时显示空值。
3. 检查 [daemon.yaml](daemon/daemon.yaml)。适配器路径相对仓库根目录或使用绝对路径。默认执行 install/bin/ne_vision_reality，优先编辑安装目录的配置，默认安装配置不存在时回退至源码配置。实机入口读取 NV_CONFIG_PATH、NV_HARDWARE_PATH 覆盖默认路径。Godot 扩展由宿主加载，可配置宿主可执行文件及 args，或由宿主自行启动，simulation 应指向实际传入的 YAML。
4. Web 和视觉进程使用同一系统用户，并设置一致的 socket_path。启动脚本可用 NV_DAEMON_CONFIG 指定替代配置，用 NV_PYTHON 指定解释器。不要运行多个 uvicorn worker。daemon.yaml 保存后需重启网站，视觉 YAML 可保存后直接重启视觉。设置按原有键和类型校验，写入前备份至同目录 .yaml.bak。表单保留注释、键顺序、路径宏。原始 YAML 按编辑内容写入。

### 从 Rerun 和旧服务迁移

CMake 的 NV_ENABLE_RERUN 默认 ON。两个适配器默认关闭 rerun_debug.enable 并开启 web_debug.enable。仍可改回 Rerun 的 online 或 file 模式。两者同时启用时，同一帧只编码一次，共用帧采用网页 JPEG 质量。只构建 Web 时可传 `-DNV_ENABLE_RERUN=OFF`。

安装自启前确认没有其他程序占用相机和串口。切换服务会停止旧进程，须先确认设备允许停机。以下为 Linux 用户级服务，使用普通部署账号执行。仅在存在旧服务时执行第一条命令。

```bash
sudo systemctl disable --now ne-vision-reality.service
./systemd/install_web_autostart.sh enable
sudo loginctl enable-linger "$USER"
systemctl --user start ne-vision-web.service
journalctl --user -u ne-vision-web.service -f
```

网页开关和脚本只启用或禁用下次用户服务自启。无人登录时从开机启动需要 linger。已手动运行的网站请先停止。希望开机同时拉起视觉时设置 auto_start_vision。回退时使用 `systemctl --user disable --now ne-vision-web.service`，然后按原项目说明恢复旧服务。macOS 使用手动启动。

## 使用和数据

- 状态图标悬停或点击查看计算机、目标、云台和全部任务统计。相机图层按需切换，两个画布可拖动和缩放。蓝、黄、红射线分别对应 IMU、参考和期望方向。
- 对齐以相机采集时刻为基准，查找不晚于该帧的最新样本。底栏可选择容差，0 ms 要求完全同戳。Δ 是当前匹配到的观测、跟踪、控制和 IMU 的最大时间差，不代表网络延迟。数据来自 20 ms 调试轮询，图像默认限 20 FPS，可能低于上限。调试队列允许丢帧，不能用作全速传感器采集。
- 实时保留最近 100 张 JPEG 和每条曲线最多 6000 个样本。拖动时间轴或点击曲线定位，LIVE 返回实时。录制回放按原始帧间隔播放，长窗口按通道抽样显示，每次最多 3000 点，文件保留原始调试包。
- 默认每 30 分钟或 2 GB 分段，保存在 `~/ne_vision_data/recordings`。limit_total_size 默认 20 GB，按时间清除最旧的未锁定段。latest_only 只保留最新段和锁定段。锁定段与当前段受保护，容量可能短暂超限。自动录制从数据源接入开始。录制中切换生产者会开启新段，手动停止后可以回放。意外退出后下次启动会重建未结束段的索引并截去不完整尾包。
- 日志抽屉保留 3000 行，托管进程采集 stdout/stderr。log_file 可指定可写的追加文件，需自行管理日志轮转。外部进程需要主动发送 LOG 才能转发内部日志。下载的数据包和配置快照分别保存，文件格式见 [PROTOCOL.md](PROTOCOL.md)。

## 验证

在 web 下执行。浏览器测试额外依赖本机 Chrome，使用临时数据目录、环回端口 9527 和模拟子进程。C++ 测试使用已配置的父目录 build。

```bash
.venv/bin/python -m pip install httpx playwright
.venv/bin/python -m unittest discover -s tests -v
cmake --build ../build --target nv_web_probe
PYTHONPATH=. .venv/bin/python tests/probe.py ../build/nv_web_probe
.venv/bin/python tests/browser_smoke.py
```
