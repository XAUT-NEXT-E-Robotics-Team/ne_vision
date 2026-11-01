# Reality 串口协议与注意事项（AI 生成）

> **AI 生成**：依据 2026-11-01 当前工作区代码整理，适用于 `ne_vision_reality`。
> 本文依据当前工作区的协议定义、规划器及收发实现整理。命中范围已接入发送链路，仓库模拟器的控制帧格式仍待同步；未经过真实 MCU / 串口硬件联调验证。

## 1. 当前接入方式

- Reality 从安装目录的 `share/ne_vision_reality/config/hardware.yaml` 读取 `hardware.serial.use_sim_serial`、`port`、`baud_rate`，帧头为 `AA 55`。
- 仓库当前配置为 `use_sim_serial: true`、`port: "/dev/cu.usbmodem3072355530341"`、`baud_rate: 921600`。模拟模式不打开串口，也不发送控制帧，而是每 10 ms 生成虚拟 IMU 和机器人信息（roll/yaw/pitch 为 0、加速度与角速度为 0、我方红色、弹速 20 m/s）。
- 接入 MCU 或外部 PTY 模拟器时，需将 `use_sim_serial` 设为 `false`，并配置对端设备路径和匹配的波特率；相机仍会正常打开。
- 驱动使用非阻塞读写和 raw 模式。对端使用与配置一致的波特率，建议 **8N1、无流控**；当前实现没有显式清除所有继承的停止位、硬件流控设置，实机应检查实际串口属性。
- 驱动支持 9600 / 57600 / 115200 / 230400 / 460800 / 921600，但这不代表 Reality 会自动选择或协商波特率。
- MCU → Vision：发送 `0x01`，更新 IMU、我方颜色和弹速。
- Vision → MCU：自瞄结果回调发送 `0x02`。规划任务配置间隔为 10 ms，但实际串口输出频率受算法运行、调度和写入结果影响，不保证固定 100 Hz，也不是每收到一帧就回一帧。

## 2. 帧格式与编码

```text
[AA][55][CMD][Payload ...][CRC16_LO][CRC16_HI]
```

| 字段 | 字节数 | 说明 |
| --- | ---: | --- |
| 帧头 | 2 | 固定字节顺序 `AA 55` |
| CMD | 1 | 命令字，决定固定 Payload 长度 |
| Payload | N | 紧凑排列的结构体内容 |
| CRC16 | 2 | 低字节在前，覆盖帧头、CMD、Payload，不包含 CRC 自身 |

协议没有长度字段、版本号、序号、时间戳、ACK 或重传机制，也没有转义。不能给同一 CMD 随意追加字段。

Reality 直接 `memcpy` 结构体，采用 `#pragma pack(push, 1)`，没有字节序转换。对接按 **4 字节 IEEE 754 float、小端字节序、1 字节 char/uint8_t** 编解码（与仓库模拟器一致）；换平台时必须检查这些假设。帧头的发送顺序仍为 `AA 55`，不要直接按小端发送整数 `0xAA55`。

| CMD | 方向 | 结构体 | Payload | 整帧 |
| --- | --- | --- | ---: | ---: |
| `0x01` | MCU → Vision | `GimbalInputProtocol_t` | **45 字节** | **50 字节** |
| `0x02` | Vision → MCU | `GimbalControlProtocol_t` | **33 字节** | **38 字节** |

输入 Payload 为 `16 + 12 + 12 + 1 + 4 = 45` 字节，当前没有临时 `count` 字段；控制 Payload 为 `1 + 8 × 4 = 33` 字节，已移除 `hit_probability`。

## 3. CMD 0x01：输入状态

以下偏移均从 0 开始。

| 字段 | 类型 | Payload 偏移 | 整帧偏移 | 含义 |
| --- | --- | ---: | ---: | --- |
| `q[4]` | float[4] | 0–15 | 3–18 | 四元数，顺序 **w, x, y, z** |
| `gyro[3]` | float[3] | 16–27 | 19–30 | x/y/z 角速度，rad/s |
| `acc[3]` | float[3] | 28–39 | 31–42 | x/y/z 加速度，m/s² |
| `out_color` | char | 40 | 43 | **我方**颜色：`'R'` = `0x52` 红，`'B'` = `0x42` 蓝 |
| `bullet_speed` | float | 41–44 | 44–47 | 弹速，m/s |
| CRC16 | uint16 | — | 48–49 | 小端 |

```cpp
#pragma pack(push, 1)
struct GimbalInputProtocol_t {
  float q[4];
  float gyro[3];
  float acc[3];
  char out_color;
  float bullet_speed;
};
#pragma pack(pop)
static_assert(sizeof(GimbalInputProtocol_t) == 45);
```

坐标轴约定为 x 向前、y 向左、z 向上，右手系，与 IMU 坐标系一致。单位与模拟器用法一致；Reality 接收回调不转换单位、不调整四元数分量顺序。姿态参考零点、旋转方向、加速度是否含重力应在实机联调时与 IMU 输出核对，不可仅凭字段名推断。

当前处理行为：

- 颜色只接受 ASCII 字符 `R/B`，不能发送数值 `0/1`，也不要传敌方颜色。非法颜色会单独打印警告并跳过该帧机器人信息更新。
- 弹速必须为有限值且在 `[0, 30]` m/s 内（含端点）；越界、NaN、Inf 会单独打印警告并跳过该帧机器人信息更新。`UpdateRobotInfo` 同样执行这些检查，不再钳制弹速或替换非法颜色。
- 接收回调检查加速度、角速度和四元数分量是否有限，并拒绝模长不大于 `1e-6` 或模长非有限的四元数；加速度、角速度和四元数分别打印异常原因，无效 IMU 数据会丢弃；机器人信息独立校验，颜色和弹速均有效时才更新。有效四元数归一化后传入算法。发送方应提供有效单位四元数。
- IMU 时间戳是执行 `UpdateImu` 时的主机单调时钟时间，并非 MCU 采样时间。配置中的 `auto_aim.main.imu_later_time`（秒，允许负数，当前为 `0.005`）加到该接收时间上用于时间补偿；协议自身不能恢复真实采样时刻。

## 4. CMD 0x02：云台控制参考与命中范围

以下为当前 `ne_serial_protocol.hpp` 的布局。发送回调使用 `GimbalControlProtocol_t output_msg{};` 零初始化，并按字段名填入状态、四个控制参考及四个命中范围偏移。

| 字段 | 类型 | Payload 偏移 | 整帧偏移 | 含义 |
| --- | --- | ---: | ---: | --- |
| `state` | uint8_t | 0 | 3 | 状态位，定义见下文 |
| `yaw` | float | 1–4 | 4–7 | 期望 yaw，rad |
| `pitch` | float | 5–8 | 8–11 | 期望 pitch，rad |
| `yaw_v` | float | 9–12 | 12–15 | 期望 yaw 角速度，rad/s |
| `pitch_v` | float | 13–16 | 16–19 | 期望 pitch 角速度，rad/s |
| `yaw_left_offset` | float | 17–20 | 20–23 | 命中范围左侧 yaw 偏移，rad |
| `yaw_right_offset` | float | 21–24 | 24–27 | 命中范围右侧 yaw 偏移，rad |
| `pitch_up_offset` | float | 25–28 | 28–31 | 命中范围上侧 pitch 偏移，rad |
| `pitch_down_offset` | float | 29–32 | 32–35 | 命中范围下侧 pitch 偏移，rad |
| CRC16 | uint16 | — | 36–37 | 小端 |

```cpp
#pragma pack(push, 1)
struct GimbalControlProtocol_t {
  uint8_t state;
  float yaw;
  float pitch;
  float yaw_v;
  float pitch_v;
  float yaw_left_offset;
  float yaw_right_offset;
  float pitch_up_offset;
  float pitch_down_offset;
};
#pragma pack(pop)
static_assert(sizeof(GimbalControlProtocol_t) == 33);
```

`state` 的位定义及当前回调映射：

| 位 | 掩码 | 含义 |
| --- | --- | --- |
| bit 0 | `0x01` | 自瞄工作状态：1 正常，0 失效 |
| bit 1 | `0x02` | 轨迹有效性：1 有效可参考，0 无效（通常未跟踪到目标） |
| bit 2–7 | `0xFC` | 当前未定义；当前回调赋值时清零 |

发送回调在 `ref.state == AIMING` 时赋 `0x03`，其他状态统一赋 `0x01`。内部有效参考会映射到 `AIMING`，无有效参考映射到 `IDLE`，后者的四个控制参考值和四个命中范围偏移默认均为零。范围计算失败也会令参考无效，最终映射到 `IDLE`。当前映射没有输出 bit 0 为 0 的分支，不能据此判断所有内部故障；也不能直接把内部枚举值作为协议状态字节。

四个控制参考直接由算法结果转为 float 赋值，当前回调不再执行 `WrapToPi`，角速度也不再折返到 `[-π, π]`。代码注释将输出描述为相对 IMU 系的期望轨迹，未考虑 ROLL；电控需核对与自身角度参考零点和正方向的一致性。

命中范围以期望位置 `(yaw, pitch)` 为原点。按照协议注释，控制端跟踪误差应位于以下矩形范围内：

```text
-yaw_right_offset  ≤ yaw 误差   ≤ yaw_left_offset
-pitch_down_offset ≤ pitch 误差 ≤ pitch_up_offset
```

这些偏移与对应角度使用相同单位（rad），最终发送值**可以为负数**。几何计算得到的是相对理想目标方向的非负幅度，规划器随后平移到当前控制参考方向；若参考方向已超出范围，某一侧偏移就可能变负。结果层和串口层均按名称原样传递，不取绝对值、不钳制为零。接口头文件中的“恒正”注释不适用于平移后的发送值。

例如 `yaw_left_offset = -0.01`、`yaw_right_offset = 0.03` 时，yaw 误差区间为 `[-0.03, -0.01]` rad，零误差不在区间内，表示沿当前参考方向仍在范围外。接收端必须保留符号，并结合 `state` bit 1 判断参考有效性。

命中范围的当前计算与传递方式：

- 规划器按目标 ID 选择装甲板尺寸：`base/1` 为大装甲板，`outpost` 为前哨站，其余为小装甲板。尺寸来自 `rm.armor`，单位 m。
- `auto_aim.ne_planner.fire_control_scale_yaw` 缩放宽度，`fire_control_scale_pitch` 缩放高度；当前 Reality 配置分别为 `1.0` 和 `1.5`。缩放倍率须有限且非负，原始尺寸须有限且大于零。
- 根据预测中心、目标 yaw 和固定安装 pitch（前哨站 −15°，其余 +15°）变换四个角点，取几何视线角偏差在左、右、下、上各方向的最大值，形成四角投影的外包矩形。角点共用中心的弹道补偿量，不逐角点重新求解弹道；该矩形是当前几何近似，不能理解为矩形内所有方向均保证命中。
- yaw 角差通过 `WrapToPi` 处理跨 ±π，pitch 差直接相减。将几何范围平移到实际控制参考时，代码采用下列公式（`L/R/D/U` 为相对理想方向的几何范围）：

```text
dy = WrapToPi(yaw_ref - yaw_des)
dp = pitch_ref - pitch_des
yaw_left_offset   = L - dy
yaw_right_offset  = R + dy
pitch_down_offset = D - dp
pitch_up_offset   = U + dp
```

- 有效结果通过 `NeGimbalControlRef_t → NeAutoAimResult_t → GimbalControlProtocol_t` 按字段名传递，double 转为 float。内部结果结构的顺序是左、右、下、上，**串口线上顺序是左、右、上、下**，不能按内部结构整体复制。
- 无效预测位置、中心或角点水平距离过近等导致范围计算失败时，规划器令参考无效；结果层不复制控制参考与范围，输出保持零值，状态为 `0x01`。

协议注释约定的是上述误差矩形，pitch 平移采用的是代码中列出的符号。接收端仍需核对自身 pitch 正方向、误差定义和边界比较方式；串口层没有额外的偏移有限性或范围检查。

**兼容性与当前限制：**

1. `hit_probability` 已从协议和发送回调中移除，以四个命中范围偏移替代。控制 Payload 由旧的 18 字节变为 33 字节，整帧由 23 变为 38 字节。CMD 仍为 `0x02`，没有版本协商，收发双方必须同步升级。
2. `tools/serial_sim.py` 的控制格式仍为旧的 `<4fB`，无法解析当前控制帧，详见第 6 节。
3. 状态和命中范围没有单独的开火许可字段，也没有数据时效信息，不能将其直接等同于完整火控判据。

## 5. CRC16

- 初始值：`0xFFFF`。
- 反射多项式：`0x8408`（对应正常表示 `0x1021`），逐位右移。
- 最终不取反、不额外异或，即 xorout = `0x0000`。
- 计算范围：前 `3 + N` 字节；结果按低字节、高字节追加。
- 仓库 `Append_CRC16_Check_Sum` / `Verify_CRC16_Check_Sum` 使用 `CRC_INIT = 0xFFFF`。单独调用 `Get_CRC16_Check_Sum` 时必须显式传入此初值，其声明的默认参数是 `0x0000`。

用于独立编码核对的 Python 示例（无需串口依赖）：

```python
import struct


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8408 if crc & 1 else 0)
    return crc


def frame(cmd, payload):
    body = bytes([0xAA, 0x55, cmd]) + payload
    return body + struct.pack('<H', crc16(body))


assert crc16(b'123456789') == 0x6F91
payload = struct.pack(
    '<4f3f3fBf',
    1, 0, 0, 0,       # q: w, x, y, z
    0, 0, 0,          # gyro
    0, 0, 9.8,        # acc，仅为编码示例
    ord('B'), 20.0,
)
input_frame = frame(0x01, payload)
# IDLE 编码示例：状态为 0x01，控制参考与命中范围均为零。
control_frame = frame(0x02, struct.pack('<B8f', 0x01, *([0.0] * 8)))
assert len(payload) == 45 and len(input_frame) == 50
assert struct.calcsize('<B8f') == 33 and len(control_frame) == 38
print(input_frame.hex(' '))
print(control_frame.hex(' '))
```

## 6. 通信与联调注意事项

- **按字节流接收**：一次读取不一定是一帧。驱动使用环形缓冲和状态机处理分段数据与连续帧；CRC 失败不分发，未知 CMD 不分发。当前 Reality 仅注册 `0x01` 接收处理器。
- **失步恢复不是无损的**：CRC 失败后重新寻找帧头，没有对已消耗字节回溯重扫；丢字节可能连带损失后续帧。协议无序号，不能直接准确统计丢帧。
- **回调只保留最新数据**：解包后覆盖处理器缓存，回调通知可能合并；慢回调不能保证逐帧处理。避免在接收回调内执行耗时操作。
- **重连不等于数据保鲜**：当前 `Open()` 默认在打开失败后每 1000 ms 重试且不限总等待时间；读错误（排除 EAGAIN/EWOULDBLOCK）会触发重连。Reality 未给 `NewProtocolHandler` 配置超时，默认 `-1` 禁用检测；对端停发但设备仍打开时，不会仅因停发自动重连。
- **发送没有重试保证**：驱动只调用一次非阻塞 `write`，短写或错误返回 false。Reality 未检查该返回值，不能把输出回调执行视为 MCU 已收到完整帧；接收端应检查完整帧和 CRC，并自行处理指令超时。
- **注意未对齐数据**：`bullet_speed` 位于 Payload 偏移 41，其他字段在整帧中也可能未对齐。MCU 不宜把任意缓冲地址直接强转为浮点指针，宜用 `memcpy` 或显式解码。
- **估算线路带宽**：在 115200、8N1 下，每字节约占 10 bit，单方向理论上限 11520 字节/s。50 字节输入帧约耗时 4.34 ms，理论上限约 230 帧/s；38 字节输出帧约耗时 3.30 ms，理论上限约 303 帧/s。100 Hz 时分别约占各方向带宽 43.4% 和 33.0%；全双工按方向计算，并预留余量。当前配置 921600 时，上述耗时与占用率为 115200 时的 1/8。PTY 测试不体现真实 UART 波特率限制。

推荐联调顺序：先同步模拟器控制帧格式，再检查 45/33 字节结构体大小和 CRC，再检查颜色、四元数顺序、角度单位及方向，然后测量实际收发频率、延迟和断线行为。

仓库的 `tools/serial_sim.py` 输入布局仍与当前协议一致，但控制格式仍为旧的 `<4fB`，无法正确解析当前控制帧。需将格式改为 `<B8f`（状态字节、四个控制参考、四个命中范围偏移），并同步修改控制包构造参数、解包变量和输出后，才能完整联调。脚本依赖 `pyserial`，在仓库根目录运行：

```bash
python3 tools/serial_sim.py --mode input --hz 100
```

需先在 `hardware.yaml` 中设 `use_sim_serial: false`、`port: "/tmp/ttyV1"`、`baud_rate: 115200`，使 Reality 与脚本默认参数匹配。脚本默认创建 `/tmp/ttyV1`，发送我方蓝色（66，即 `'B'`）、弹速 20 m/s 的模拟状态；当前脚本的返回控制帧解析尚不兼容新布局。脚本会替换同名链接，启动前应确认该路径用于本次模拟。Reality 仍依赖相机、模型及正常启动的自瞄流程，串口可用不等于必然有控制输出。

`tools/sim_virtual_serial_port.py` 是旧的 float32 + int32 回环测试，Payload 仅 8 字节，**与本协议不兼容**。Reality 文件顶部的“立即回环”说明也与当前执行逻辑不一致，应以实际回调逻辑为准。

## 7. 实现依据

- [协议结构体定义](../adapters/ne_vision_reality/include/ne_vision_reality/ne_serial_protocol.hpp)
- [Reality 串口初始化及收发回调](../adapters/ne_vision_reality/src/ne_vision_reality.cpp)
- [串口驱动头文件：封包、缓存与超时默认值](../drivers/ne_serial_driver/include/ne_serial_driver/ne_serial_driver.hpp)
- [串口驱动实现：打开、重连、解包与写入](../drivers/ne_serial_driver/src/ne_serial_driver.cpp)
- [CRC16 实现](../drivers/ne_serial_driver/src/crc.cpp)
- [自瞄输入校验、状态及任务调度](../ne_vision/src/ne_auto_aim.cpp)
- [命中范围计算及参考方向平移](../ne_vision/src/ne_planner.cpp)
- [内部控制参考与范围定义](../ne_vision/include/ne_vision/interfaces/ne_gimbal_control_ref.hpp)
- [自瞄结果默认值](../ne_vision/include/ne_vision/ne_auto_aim.hpp)
- [Reality 硬件与串口配置](../adapters/ne_vision_reality/config/hardware.yaml)
- [Reality 算法配置](../adapters/ne_vision_reality/config/config.yaml)
- [协议模拟器](../tools/serial_sim.py)
