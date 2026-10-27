# ne_hik_driver 使用文档

**海康相机驱动（MVS SDK）：负责打开相机、取流、像素格式转换、安装方向补偿和断线重连，每帧通过回调交给用户。**

## 一、参数 `NeHikDriverParams_t`

| 字段             | 类型    | 默认   | 说明      |
| --- | --- | --- | --- |
| `serial_number` | string | `""` | 指定相机序列号。**目前留空 = 用枚举到的第一台** |
| `exposure_us`   | float | 5000 | 曝光时间，单位微秒。仅 `auto_exposure=false` 时生效 |
| `gain_db`       | float | 0 | 增益，单位 dB。仅 `auto_gain=false` 时生效 |
| `auto_exposure` | bool  | false | 自动曝光
| `auto_gain`     | bool | false | 自动增益 会引入噪声和亮度波动 |
| `width` / `height` | int | 0 | 分辨率。`0` = 不修改，保持相机当前设置 |
| `pixel_format`  | enum | `AUTO` | 目标像素格式，见下方说明 |
| `watchdog_ms`   | int | 500 | 超过这时长没出图就判定掉线 |
| `retry_interval_ms` | int | 500 | 打开/重连失败后，隔多久再试一次 |
| `image_orientation` | enum | `NORMAL` | `NORMAL` 正装；`ROTATE_180` 倒装，最终图像旋转 180° |

--倒装模式优先设置相机的 `ReverseX` 和 `ReverseY` 节点，在相机端完成 180°
旋转，主机端不复制像素。若相机不支持其中一个或两个节点，驱动会根据读回的
实际状态，只对缺少的方向执行软件补翻；软件补翻使用复用的图像缓冲区。

--像素格式说明：「`pixel_format` 可取 `AUTO`（不改相机当前格式）、`MONO8`（灰度）、`BAYER_RG8/BG8/GB8/GR8`（拜耳原始）、`RGB8`、`BGR8`。
  回调拿到的都是 `cv::Mat`：灰度是单通道 `CV_8UC1`，其余是 3 通道 `CV_8UC3`（驱动内部统一转BGR）。**要彩色就用 `BGR8`**（相机内部转换，省主机 CPU）」

## 二、接口

**构造** `NeHikDriver(camera_name, callback, params)`

仅保存名字、回调和参数，**不打开相机、不建线程、不会失败**。其中：

- `camera_name`：仅用于日志

- `callback`：帧回调，签名：
`void(cv::Mat& frame, std::chrono::steady_clock::time_point stamp)`
在 **SDK 的取流线程**里被调用

- 对象禁止拷贝（内部持有设备句柄）

**析构** `~NeHikDriver()`

自动调用 `Stop()`。

**`void Open()`**

启动内部看门狗线程，线程里异步打开相机，函数**立即返回**。

- 返回时相机**未必已经打开**，用 `IsOpen()` 判断
- 重复调用会被忽略（已经开过就直接返回）
- 打开成功后的工作：曝光/增益/像素格式/分辨率设置 → 注册回调 → 开流

**`void Stop()`**

停止顺序：发停止信号 → 让看门狗线程退出并 join → 关相机 → SDK 反初始化。

- 可以安全重复调用
- 析构时会自动调用，一般无需手动调

**`bool IsOpen() const`**

相机当前是否已打开。

**`uint64_t frame_count() const`**

自开流以来累计收到的帧数。

**`int64_t ms_since_last_frame() const`**

距最近一帧经过了多少毫秒。**若从未收到过帧，返回 `-1`**（注意和正常毫秒值区分）。

**`bool device_lost() const`**

是否收到过 SDK 的"设备断开"通知。

**`std::string GetCameraName() const`** / **`std::string GetName() const`**

前者返回构造时传入的名字，后者固定返回 `"ne_hik_driver"`。

**以下为内部接口，外部不要调用**：

| 接口                 | 由谁调用 |
| `onFrame()`         | MVS SDK 的取流回调 |
| `onDeviceLost()`    | MVS SDK 的异常回调（设备断开） |
| `ReconnectDevice()` | 看门狗线程 |

## 三、线程说明

| 构造、`Open``Stop``IsOpen``frame_count``ms_since_last_frame``device_lost`| ->主线程
| 帧回调、`onDeviceLost`  |     ->.**MVS SDK 的线程** 
| 打开相机、掉线检测、重连   |     ->   驱动的看门狗线程 


## 四、生命周期

```
构造        只存配置，不打开相机
  |
Open()      起看门狗线程
  |            └─ 循环尝试打开相机（失败按 retry_interval_ms 重试）
  |            └─ 打开成功后：每 watchdog_ms/2 检查是否出图
  |            └─ 掉线（断开标志 或 超时无帧）：阻塞式重连直到成功
  |            （每帧到达 → 触发你的回调）
Stop()/析构   停线程 → 关相机 → SDK 反初始化
```

## 五、注意事项

1. 回调里别做重活：它在 SDK 取流线程执行，堵住它会丢帧，甚至触发看门狗误判。
2. `frame` 只在回调期间有效：注册的是 `bAutoFree=true`，回调一返回 SDK 就回收缓冲。要留用必须 `frame.clone()`。
3. 通道数不一定是 3：`Mono8` 给的是 1 通道，`BGR8`/`RGB8`/`Bayer` 才是 3 通道。下游请按 `frame.channels()` 判断。
4. 设置失败当前不会报错（已知问题）：曝光、增益、像素格式、分辨率的 `MV_CC_Set*` 调用都没检查返回值。相机不支持某个值时（例如不支持 `BGR8`），会静默保持它自己的设置，出错注意排查。
5. 未识别的像素格式会被当成单通道灰度，静默处理，当前不会报错。
6. 多相机需填 `serial_number`。
7. 固定帧率未实现：相机没有开帧率锁定。

## 六，测试方式

测试程序：`drivers/ne_hik_driver/test/ne_hik_driver_test.cpp`（自带 `main`），只依赖相机和 OpenCV，不需要串口或其他模块。接好相机后即可运行。

构建（只编这一个目标）：

```bash
cmake --build build --target ne_hik_driver_test
```

运行：

```bash
./build/drivers/ne_hik_driver/ne_hik_driver_test
```

运行后程序会打开相机，把每一帧显示在窗口里，按 `Esc` 退出。

默认使用正装模式，倒装模式通过参数启动：

```bash
./build/drivers/ne_hik_driver/ne_hik_driver_test inverted
```

注意事项：

- 先确认 MVS 能识别到相机（可以先打开一次 `MVS.app` 看看）。
- `imshow` 需要图形界面，纯 SSH / 无显示环境跑不了。
- 相机没接上时，程序会一直打印"打开失败，N ms 后重试"，不会退出，按 `Ctrl+C` 结束。
