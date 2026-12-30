# ROS 2 串口通信协议文档（`ne_serial_ros2`）

> 适用模块：`adapters/ros2/ne_serial_ros2`（配置位于 `adapters/ros2/ne_vision_bringup/config/serial_ros2.yaml`）
> 最后更新：2026-12-30

本文档定义上位机 ROS 2 串口网关节点 `ne_serial_ros2` 与下位机（MCU）之间的二进制通信协议，覆盖**自瞄云台通道（`0x01` / `0x02`）**与**导航底盘通道（`0x03` / `0x04`）**。

---

## 1. 串口参数与运行机制

- 默认配置位于 `adapters/ros2/ne_vision_bringup/config/serial_ros2.yaml`：
  - `serial_port`: `"/dev/ttyACM0"`
  - `baud_rate`: `921600`（驱动支持 9600 / 57600 / 115200 / 230400 / 460800 / 921600；**强烈建议使用 `921600`**，详见第 7 节带宽估算）
  - 串口格式：**8N1、无流控、raw 模式**
  - `use_sim_serial`: `false`（设为 `true` 时不打开物理串口，仅每 10 ms 发布虚拟 `DownToAutoaim`）
  - `enable_nav_protocol`: `true`（控制是否启用 `0x03` / `0x04` 导航通道）
  - `enable_twist_bridge`: `false`（设为 `true` 时额外订阅 `/cmd_vel_mpc` 的 `geometry_msgs/msg/Twist` 直通写入导航速度缓存；实车接 `nav_decision` 时应保持 `false`，避免双源抢写）
- **收发模型**：
  - **接收（RX）**：按字节流状态机解包，CRC16 通过后直接触发对应 CMD 的接收回调并发布 ROS 2 话题。
  - **发送（TX）**：采用**双独立定频线程**，通过整帧发送互斥锁共享同一物理串口，互不交错：
    - 自瞄发送线程：默认 `autoaim_tx_hz: 500.0` Hz，断流超时 `autoaim_tx_timeout_ms: 200` ms。
    - 导航发送线程：默认 `nav_tx_hz: 100.0` Hz，断流超时 `nav_tx_timeout_ms: 250` ms。

---

## 2. 通用帧格式与编码约定

```text
[AA][55][CMD][Payload ...][CRC16_LO][CRC16_HI]
```

| 字段 | 字节数 | 说明 |
| --- | ---: | --- |
| 帧头 | 2 | 固定字节顺序 `0xAA 0x55`（注意按字节顺序发送，不要按小端 `uint16` 直接发送） |
| CMD | 1 | 命令字，唯一决定固定 Payload 长度 |
| Payload | N | `#pragma pack(push, 1)` 紧凑结构体直接 `memcpy` |
| CRC16 | 2 | DJI CRC16（多项式 `0x8408` 反射形式，初值 `0xFFFF`），小端字节序（低字节在前），覆盖帧头 + CMD + Payload |

编码假设：**小端字节序、4 字节 IEEE 754 `float`、1 字节 `char`/`uint8_t`**。协议无长度字段、无版本号、无序号、无转义；修改任意 CMD 的结构体时，上位机与下位机必须同步更新。

### 命令字总览

| CMD | 方向 | 结构体 | Payload 长度 | 整帧长度 | 默认频率 | 对应 ROS 2 话题 | 状态 |
| --- | --- | --- | ---: | ---: | ---: | --- | --- |
| `0x01` | MCU → 上位机 | `GimbalInputProtocol_t` | **49 B** | **54 B** | 随 MCU 上报 | 发布 `/ne_vision/down_to_autoaim`（`DownToAutoaim`） | 已启用 |
| `0x02` | 上位机 → MCU | `GimbalControlProtocol_t` | **33 B** | **38 B** | 500 Hz | 订阅 `/ne_vision/autoaim_to_down`（`AutoaimToDown`） | 已启用 |
| `0x03` | MCU → 上位机 | `NavRxProtocol_t` | **1 B** | **6 B** | 随 MCU 上报 | 发布 `/ne_vision/down_to_nav`（`DownToNav`） | 占位（暂不使用） |
| `0x04` | 上位机 → MCU | `NavTxProtocol_t` | **13 B** | **18 B** | 100 Hz | 订阅 `/ne_vision/nav_to_down`（`NavToDown`）及可选 `/cmd_vel_mpc`（`Twist`） | 已启用 |

---

## 3. CMD `0x01`：云台输入状态（MCU → 上位机）

Payload 共 **49 字节**，整帧 **54 字节**，偏移均从 0 开始：

| 字段 | 类型 | Payload 偏移 | 整帧偏移 | 单位 / 含义 |
| --- | --- | ---: | ---: | --- |
| `q[4]` | `float[4]` | 0–15 | 3–18 | IMU 四元数，顺序 **`w, x, y, z`** |
| `gyro[3]` | `float[3]` | 16–27 | 19–30 | 三轴角速度 `x, y, z`，单位 **rad/s** |
| `acc[3]` | `float[3]` | 28–39 | 31–42 | 三轴加速度 `x, y, z`，单位 **m/s²** |
| `big_to_small_yaw` | `float` | 40–43 | 43–46 | 大 YAW 到小 YAW 的相对偏航角，单位 **rad** |
| `our_color` | `char` | 44 | 47 | **我方**颜色 ASCII：`R`（`0x52`）红方，`B`（`0x42`）蓝方 |
| `bullet_speed` | `float` | 45–48 | 48–51 | 当前弹速，单位 **m/s** |
| `CRC16` | `uint16_t` | — | 52–53 | 小端 CRC16 |

```cpp
#pragma pack(push, 1)
struct GimbalInputProtocol_t
{
  float q[4];      // w, x, y, z
  float gyro[3];   // rad/s
  float acc[3];    // m/s^2
  float big_to_small_yaw; // rad，仅哨兵
  char  our_color; // 'R' or 'B'
  float bullet_speed; // m/s
};
#pragma pack(pop)
static_assert(sizeof(GimbalInputProtocol_t) == 49);
```

**约定与校验规则**：
- 坐标系为右手系：`x` 向前、`y` 向左、`z` 向上，与 IMU 坐标系一致。
- 接收节点校验：`acc`/`gyro`/`q` 均为有限值且四元数模长 `> 1e-6`、`big_to_small_yaw` 为有限值、`our_color` 必须为 `R` 或 `B`、`bullet_speed` 为有限值且在 `[0, 30]` m/s 内；任一项非法将丢弃该帧并限流告警（1 Hz）。
- 串口节点将原始四元数分量和 `big_to_small_yaw` 发布至 `/ne_vision/down_to_autoaim`；四元数归一化由自瞄节点完成。

---

## 4. CMD `0x02`：云台自瞄控制（上位机 → MCU）

Payload 共 **33 字节**，整帧 **38 字节**，偏移均从 0 开始：

| 字段 | 类型 | Payload 偏移 | 整帧偏移 | 单位 / 含义 |
| --- | --- | ---: | ---: | --- |
| `state` | `uint8_t` | 0 | 3 | 状态位掩码（见下表） |
| `yaw` | `float` | 1–4 | 4–7 | 期望 yaw 角，相对 IMU 系（未考虑 roll），单位 **rad** |
| `pitch` | `float` | 5–8 | 8–11 | 期望 pitch 角，相对 IMU 系（未考虑 roll），单位 **rad** |
| `yaw_v` | `float` | 9–12 | 12–15 | 期望 yaw 角速度前馈，单位 **rad/s** |
| `pitch_v` | `float` | 13–16 | 16–19 | 期望 pitch 角速度前馈，单位 **rad/s** |
| `yaw_left_offset` | `float` | 17–20 | 20–23 | 命中窗口左边界偏移（相对 `yaw`），单位 **rad** |
| `yaw_right_offset` | `float` | 21–24 | 24–27 | 命中窗口右边界偏移（相对 `yaw`），单位 **rad** |
| `pitch_up_offset` | `float` | 25–28 | 28–31 | 命中窗口上边界偏移（相对 `pitch`），单位 **rad** |
| `pitch_down_offset` | `float` | 29–32 | 32–35 | 命中窗口下边界偏移（相对 `pitch`），单位 **rad** |
| `CRC16` | `uint16_t` | — | 36–37 | 小端 CRC16 |

```cpp
#pragma pack(push, 1)
struct GimbalControlProtocol_t
{
  uint8_t state;
  float   yaw, pitch, yaw_v, pitch_v;
  float   yaw_left_offset, yaw_right_offset, pitch_up_offset, pitch_down_offset;
};
#pragma pack(pop)
static_assert(sizeof(GimbalControlProtocol_t) == 33);
```

**`state` 位定义与超时行为**：
- `bit 0`：自瞄工作是否正常（`1` 正常，`0` 失效/离线）
- `bit 1`：轨迹参考是否有效（`1` 有效可采信，`0` 无目标/不可采信）
- 实际取值：
  - `0x00`（`0b00000000`）：自瞄停止/异常，或超过 `autoaim_tx_timeout_ms`（默认 200 ms）未收到 `/ne_vision/autoaim_to_down`（此时整包其余字段全为 0）
  - `0x01`（`0b00000001`）：自瞄运行正常但无目标（`IDLE` / `WARNING`），电控不应采信轨迹
  - `0x03`（`0b00000011`）：自瞄锁定跟踪中（`AIMING`），电控可采信期望位置/速度与命中范围
- **命中窗口定义**：以期望角度 `(yaw, pitch)` 为原点，当云台实际跟踪误差落在 `[-yaw_right_offset, yaw_left_offset]` × `[-pitch_down_offset, pitch_up_offset]` 矩形内时理论可命中（注意保留负偏移语义）。

---

## 5. CMD `0x03`：导航下位机反馈（MCU → 上位机，当前占位）

Payload 共 **1 字节**，整帧 **6 字节**：

| 字段 | 类型 | Payload 偏移 | 整帧偏移 | 含义 |
| --- | --- | ---: | ---: | --- |
| `reserved` | `uint8_t` | 0 | 3 | 占位字节，当前无业务含义 |
| `CRC16` | `uint16_t` | — | 4–5 | 小端 CRC16 |

```cpp
#pragma pack(push, 1)
struct NavRxProtocol_t
{
  uint8_t reserved{0};
};
#pragma pack(pop)
static_assert(sizeof(NavRxProtocol_t) == 1);
```

- 该处理器注册超时为 `-1`（不检测接收超时），下位机不发送 `0x03` 不会影响串口正常运行或触发重连。
- 收到合法 `0x03` 帧时，默认发布 `valid = false, mode = 0` 至 `/ne_vision/down_to_nav`。

---

## 6. CMD `0x04`：导航底盘速度控制（上位机 → MCU）

Payload 共 **13 字节**，整帧 **18 字节**，偏移均从 0 开始：

| 字段 | 类型 | Payload 偏移 | 整帧偏移 | 单位 / 含义 |
| --- | --- | ---: | ---: | --- |
| `cmd_vx` | `float` | 0–3 | 3–6 | 期望 x 方向线速度（前正后负），单位 **m/s** |
| `cmd_vy` | `float` | 4–7 | 7–10 | 期望 y 方向线速度（左正右负），单位 **m/s** |
| `cmd_wz` | `float` | 8–11 | 11–14 | 期望 z 轴角速度（逆时针为正），单位 **rad/s** |
| `chassis_mode` | `uint8_t` | 12 | 15 | 底盘模式字（预留，暂未定义枚举，默认 `0`） |
| `CRC16` | `uint16_t` | — | 16–17 | 小端 CRC16 |

```cpp
#pragma pack(push, 1)
struct NavTxProtocol_t
{
  // 注意线速度单位是 m/s，角速度单位是 rad/s，底盘必须按此单位执行，否则会影响 MPC 追踪
  float   cmd_vx{0.0f};
  float   cmd_vy{0.0f};
  float   cmd_wz{0.0f};
  uint8_t chassis_mode{0}; // 预留，暂未定义具体模式
};
#pragma pack(pop)
static_assert(sizeof(NavTxProtocol_t) == 13);
```

**关键约定与安全保护**：
1. **严格单位要求**：`cmd_vx`、`cmd_vy` 单位必须为 **m/s**，`cmd_wz` 单位必须为 **rad/s**（右手系，前/左/逆时针为正），下位机底盘速度闭环必须严格按此单位标定执行，否则会导致 `ne_nav` 的 TinyMPC 轨迹跟踪产生稳态误差或震荡。
2. **不做坐标系变换**：上位机直接发送底盘系速度矢量（由 `nav_decision` 经 `/ne_vision/nav_to_down` 统一转发，或调试时启用 `enable_twist_bridge` 直通 `/cmd_vel_mpc`），不做云台/底盘坐标系转换，坐标系映射由电控完成。
3. **非有限值拦截**：若 `vx`/`vy`/`wz` 中出现 `NaN` 或 `Inf`，发送前强制清零为 `{0.0f, 0.0f, 0.0f, 0}`。
4. **断流超时停车**：超过 `nav_tx_timeout_ms`（默认 250 ms）未收到新的导航速度消息（或启动后尚未收到），自动发送 `{0.0f, 0.0f, 0.0f, 0}`；节点析构退出前也会主动补发一帧 `{0.0f, 0.0f, 0.0f, 0}`。电控端仍建议独立保留底盘指令超时停车保护。

---

## 7. 带宽估算与联调注意事项

### 7.1 串口带宽估算（8N1，每字节 10 bit）

| 波特率 | 单向理论上限 | 上行假设（`0x01` @ 500 Hz） | 下行默认（`0x02` @ 500 Hz + `0x04` @ 100 Hz） | 评估 |
| ---: | ---: | ---: | ---: | --- |
| `115200` | 11,520 B/s | 27,000 B/s（超载 234%） | 19,000 + 1,800 = 20,800 B/s（超载 181%） | **不可用** |
| `460800` | 46,080 B/s | 27,000 B/s（58.6%） | 20,800 B/s（45.1%） | 可用 |
| `921600` | 92,160 B/s | 27,000 B/s（29.3%） | 20,800 B/s（22.6%） | **推荐** |

### 7.2 联调注意点

- **未对齐内存访问**：整帧中 `float` 字段（如 `0x01` 的 `q`/`bullet_speed`、`0x02` 的 `yaw`、`0x04` 的 `cmd_vx`/`cmd_vy`/`cmd_wz`）相对帧起始地址并不按 4 字节对齐。MCU 端解析时**不要直接强转指针**，请使用 `memcpy` 到本地结构体或逐字节解码。
- **多线程并发发送**：上位机 `NeSerialDriver::Transmit()` 已加整帧发送互斥锁，并处理非阻塞短写与 `EINTR`/`EAGAIN`，确保 `0x02` 与 `0x04` 双线程并发发送不会出现字节交错。
- **CRC16 校验参考（Python）**：

```python
import struct

def crc16_dji(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if (crc & 1) else (crc >> 1)
    return crc & 0xFFFF

def pack_frame(cmd: int, payload: bytes) -> bytes:
    body = bytes([0xAA, 0x55, cmd]) + payload
    return body + struct.pack("<H", crc16_dji(body))

# 示例 1：CMD 0x01（54 B，大小 YAW 相对角为 0 rad）
f01 = pack_frame(0x01, struct.pack("<4f3f3ffBf", 1, 0, 0, 0, 0, 0, 0, 0, 0, 9.8, 0.0, ord("R"), 20.0))
# 示例 2：CMD 0x02（38 B，IDLE）
f02 = pack_frame(0x02, struct.pack("<B8f", 0x01, *([0.0] * 8)))
# 示例 3：CMD 0x03（6 B，占位）
f03 = pack_frame(0x03, struct.pack("<B", 0))
# 示例 4：CMD 0x04（18 B，vx=1.0 m/s, vy=-0.5 m/s, wz=0.3 rad/s, mode=0）
f04 = pack_frame(0x04, struct.pack("<3fB", 1.0, -0.5, 0.3, 0))
assert (len(f01), len(f02), len(f03), len(f04)) == (54, 38, 6, 18)
```

---

## 8. 源码依据

- 协议结构体与打包/解包：`adapters/ros2/ne_serial_ros2/include/ne_serial_ros2/serial_protocols.hpp`
- 串口 ROS 2 节点实现：`adapters/ros2/ne_serial_ros2/src/ne_serial_node.cpp`
- 串口参数配置：`adapters/ros2/ne_vision_bringup/config/serial_ros2.yaml`
- 底层串口驱动与 CRC16：`drivers/ne_serial_driver/include/ne_serial_driver/ne_serial_driver.hpp`、`drivers/ne_serial_driver/src/ne_serial_driver.cpp`、`drivers/ne_serial_driver/src/crc.cpp`
- ROS 2 消息定义：`adapters/ros2/ne_vision_interfaces/msg/`
