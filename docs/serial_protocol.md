# Reality 串口协议与注意事项（AI 生成）

> **AI 生成**：依据 2026-10-18 当前工作区代码整理，适用于 `ne_vision_reality`。
> 本文描述当前实现及其限制，未经过真实 MCU / 串口硬件联调验证；后续代码修改时需同步更新。

## 1. 当前接入方式

- Reality 端口在代码中固定为 `/tmp/ttyV1`，波特率固定为 `115200`，帧头为 `AA 55`。当前 YAML 没有串口配置项；换用真实设备需要修改初始化参数并重新编译。
- 驱动使用非阻塞读写和 raw 模式。对端建议使用 **115200、8N1、无流控**；当前实现没有显式清除所有继承的停止位、硬件流控设置，实机应检查实际串口属性。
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
| `0x02` | Vision → MCU | `GimbalControlProtocol_t` | **18 字节** | **23 字节** |

旧文档的接收 Payload 44 字节、整帧 49 字节不符合当前结构体，正确计算是 `16 + 12 + 12 + 1 + 4 = 45` 字节。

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
- IMU 时间戳是执行 `UpdateImu` 时的主机单调时钟时间，并非 MCU 采样时间。配置中的 `imu_stamp_offset` 可用于已有时间偏移补偿；协议自身不能恢复真实采样时刻。

## 4. CMD 0x02：云台控制参考

| 字段 | 类型 | Payload 偏移 | 整帧偏移 | 含义 |
| --- | --- | ---: | ---: | --- |
| `state` | uint8_t | 0 | 3 | 状态位，定义见下文；当前发送端尚未赋值 |
| `yaw` | float | 1–4 | 4–7 | 期望 yaw，rad |
| `pitch` | float | 5–8 | 8–11 | 期望 pitch，rad |
| `yaw_v` | float | 9–12 | 12–15 | 期望 yaw 角速度，rad/s |
| `pitch_v` | float | 13–16 | 16–19 | 期望 pitch 角速度，rad/s |
| `hit_probability` | uint8_t | 17 | 20 | 预留命中概率，**目前恒为 0** |
| CRC16 | uint16 | — | 21–22 | 小端 |

```cpp
#pragma pack(push, 1)
struct GimbalControlProtocol_t {
  uint8_t state;
  float yaw;
  float pitch;
  float yaw_v;
  float pitch_v;
  uint8_t hit_probability;
};
#pragma pack(pop)
static_assert(sizeof(GimbalControlProtocol_t) == 18);
```

`state` 的位定义来自当前结构体注释：

| 位 | 掩码 | 含义 |
| --- | --- | --- |
| bit 0 | `0x01` | 自瞄工作状态：1 正常，0 失效 |
| bit 1 | `0x02` | 轨迹有效性：1 有效可参考，0 无效（通常未跟踪到目标） |
| bit 2–7 | `0xFC` | 当前未定义；建议后续发送实现清零 |

**定义已添加，但发送逻辑尚未实现**：回调仍声明 `GimbalControlProtocol_t output_msg;`，没有初始化结构体，也没有给 `output_msg.state` 赋值。因此线上状态字节为未初始化内容，不能据此判断工作状态或轨迹有效性；CRC 通过也不代表该状态有意义。内部状态枚举到位标志的映射尚未实现，不能直接假设枚举数值就是协议状态。

新增状态字节使控制 Payload 从 17 增至 18 字节，后续字段及 CRC 均后移 1 字节；CMD 仍为 `0x02`，没有版本协商，旧接收端必须同步更新。

代码注释将输出描述为相对 IMU 系的期望轨迹，未考虑 ROLL；电控需核对与自身角度参考零点和正方向的一致性。

**当前实现的关键限制：**

1. 四个浮点字段发送前都经过 `WrapToPi`，其实现为 `std::remainder(value, 2π)`，结果位于 `[-π, π]`。这不仅作用于角度，也作用于两个角速度；较大的角速度会发生数值折返，接收端无法从帧中恢复原始速度。不要把当前速度字段视为未经修改的规划器输出。
2. `hit_probability` 虽在注释中约定 0 表示无目标，但功能未实装，有目标时也发送 0。目前不存在可信的命中概率刻度或开火许可语义。
3. 内部有 `IDLE/AIMING` 状态和参考值有效性，但 Reality 尚未将其写入新增的 `state`，也没有按状态过滤发送。无有效参考的结果回调会发送默认的四个零值；全零参考也可能是合法姿态，因此不能仅凭数值区分无目标与有效零位目标。
4. 当前帧不能独立提供完整火控判据。接入实际控制前，应明确有效性、失联处理与开火许可约定；这是待完善的接口约定，不是已有协议能力。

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
# 显式设 state=0，仅展示新布局编码，不代表当前回调已初始化该字段。
control_frame = frame(0x02, struct.pack('<B4fB', 0, 0, 0, 0, 0, 0))
assert len(payload) == 45 and len(input_frame) == 50
assert len(control_frame) == 23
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
- **估算线路带宽**：在 115200、8N1 下，每字节约占 10 bit，单方向理论上限 11520 字节/s。50 字节输入帧约耗时 4.34 ms，理论上限约 230 帧/s；23 字节输出帧约耗时 2.00 ms，理论上限约 500 帧/s。100 Hz 时分别约占各方向带宽 43.4% 和 20.0%；全双工按方向计算，并预留余量。PTY 测试不体现真实 UART 波特率限制。

推荐联调顺序：先检查 45/18 字节结构体大小和 CRC，再检查颜色、四元数顺序、角度单位及方向，然后测量实际收发频率、延迟和断线行为。

仓库的 `tools/serial_sim.py` 输入布局仍与当前协议一致，但控制格式仍为旧的 `<4fB`，无法正确解析新增 `state` 后的控制帧。需将格式改为 `<B4fB`，并同步修改控制包构造参数、解包变量和输出后，才能完整联调。脚本依赖 `pyserial`，在仓库根目录运行：

```bash
python3 tools/serial_sim.py --mode input --hz 100
```

默认创建 `/tmp/ttyV1`，发送我方蓝色（66，即 `'B'`）、弹速 20 m/s 的模拟状态；当前脚本的返回控制帧解析尚不兼容新布局。脚本会替换同名链接，启动前应确认该路径用于本次模拟。Reality 仍依赖相机、模型及正常启动的自瞄流程，串口可用不等于必然有控制输出。

`tools/sim_virtual_serial_port.py` 是旧的 float32 + int32 回环测试，Payload 仅 8 字节，**与本协议不兼容**。Reality 文件顶部的“立即回环”说明也与当前执行逻辑不一致，应以实际回调逻辑为准。

## 7. 实现依据

- [Reality 结构体、串口初始化及收发回调](../adapters/ne_vision_reality/src/ne_vision_reality.cpp)
- [串口驱动头文件：封包、缓存与超时默认值](../drivers/ne_serial_driver/include/ne_serial_driver/ne_serial_driver.hpp)
- [串口驱动实现：打开、重连、解包与写入](../drivers/ne_serial_driver/src/ne_serial_driver.cpp)
- [CRC16 实现](../drivers/ne_serial_driver/src/crc.cpp)
- [自瞄输入校验、状态及任务调度](../ne_vision/src/ne_auto_aim.cpp)
- [自瞄结果默认值](../ne_vision/include/ne_vision/ne_auto_aim.hpp)
- [WrapToPi 实现](../ne_vision/include/ne_vision/utils/ne_math.hpp)
- [Reality 配置](../adapters/ne_vision_reality/config/config.yaml)
- [协议模拟器](../tools/serial_sim.py)
