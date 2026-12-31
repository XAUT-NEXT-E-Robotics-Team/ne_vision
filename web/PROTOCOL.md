# NVDB v1

Unix stream socket，默认 `/tmp/ne_vision_debug.sock`，权限 0600。一个生产者按顺序写完整包。断开后重连并重发元数据。C++ 发送线程有 48 个待发包的上限，满时淘汰最旧的完整包，部分发送失败则关闭连接。守护进程先记录再分发。每个浏览器独立排队，图像只保留一张待发帧。

## 线格式

28 字节定长头，不填充，小端，对应 Python `struct.Struct("<4sHHQQI")`。

| 偏移 | 类型 | 含义 |
| --- | --- | --- |
| 0 | char[4] | NVDB |
| 4 | u16 | 版本 1 |
| 6 | u16 | 消息类型 |
| 8 | u64 | mono_ns，steady_clock 时间戳，纳秒 |
| 16 | u64 | wall_ms，Unix 毫秒，仅时钟锚点有效，其他包为 0 |
| 24 | u32 | 后续载荷字节数，不含头，最大 16 MiB |

IMAGE_JPEG 是未叠加标注的 JPEG，其他载荷为 UTF-8 JSON 对象。无效浮点数写 null。长度单位 m，角度 rad，角速度 rad/s，四元数按 w,x,y,z，颜色 R/B/N。64 位时间戳在浏览器用 BigInt，JSON 内纳秒值用十进制字符串。

| ID | 类型 | 时间来源 | 载荷字段 |
|---|---|---|---|
|1|SESSION_META|握手及每 3 秒一次的时钟采样|session_id, adapter, camera_matrix [fx,fy,cx,cy], dist_coeffs [k1,k2,p1,p2,k3], gimbal_to_camera {q,t}, dims {small,large,outpost} 对应 [宽,高]|
|2|IMAGE_JPEG|cap_stamp|JPEG 字节|
|3|ARMORS_2D|cap_stamp|our_color, frame_w, frame_h, armors[] 含 LT, LB, RT, RB, center 像素坐标对及 armor_id, armor_color|
|4|ARMORS_3D|cap_stamp|imu_quat, gimbal_to_camera, aim_id, armors[] 含 t,q,yaw，可选 small_yaw_offset <!-- [AI实现] -->|
|5|AIM_STATE|cap_stamp|has_target, armor_id, all_armors[] 为 [x,y,z,yaw]，有效模型另含 model_dis, model_yaw, model_omega, z1,z2,z3,r1,r2 和下述滤波诊断字段，可选同帧落点字段 <!-- [AI实现] -->|
|6|CONTROL_REF|control_stamp|cap_stamp, control_stamp, armor_id, valid, yaw_ref,pitch_ref,yaw_v_ref,pitch_v_ref,yaw_left_offset,yaw_right_offset,pitch_up_offset,pitch_down_offset,yaw_des,pitch_des|
|7|IMU|receive_stamp|quat, gyro, yaw, pitch, yaw_rate, pitch_rate|
|8|ROBOT_STATE|通道 header.stamp|our_color, bullet_speed|
|9|PROFILER|采样时刻|entries[] 含 name,last_ms,avg_ms,last_hz,avg_hz|
|10|LOG|日志产生时刻|level,text，可选|

按 session_id 隔离单调时钟。墙钟显示使用锚点 wall_ms 加上样本与锚点的 mono_ns 差值除以 10⁶。配对、排序、曲线均使用单调时间。<!-- [AI实现] --> 三维世界点先减去同帧 small_yaw_offset（旧包缺省为零），再用 IMU 姿态逆旋转到云台系、减去相机平移，最后用外参逆旋转进入光学系。方向射线不减平移。仅对正深度应用 Brown–Conrady 畸变。参考范围由参考角分别减右、加左、减下、加上，不跨角度分支归一化。

<!-- === [AI实现] 开始 === -->
## AIM_STATE 同帧预测落点

青色十字表示按拍摄时刻姿态、规划器弹速和指定水平距离计算的模型预测值。它不表示相机实际检测到了弹丸。此扩展沿用 v1 包头和索引，旧客户端可忽略附加字段，旧录像缺少字段时不画落点。

- `impact_point` 为世界系 [x,y,z]，单位 m，与 `armors[].t`、`all_armors` 一样以大 Yaw 为原点。投影使用随包的 `imu_quat` 和 `small_yaw_offset`，外参优先取同帧 ARMORS_3D，否则取 SESSION_META。
- `impact_default_range` 为 false 时，取本次预测目标相对小 Yaw 的水平距离。无目标或预测失败时按 3 m 估算并标 true，允许 `has_target=false`。弹速不大于 1 m/s、距离不大于 0.2 m、姿态无效、同步器返回异时端点或弹道计算失败时省略落点。
- 规划器从拍摄姿态扣除静态角偏置，云台下俯为正，传给弹道高度函数时转换为上仰为正。枪口前伸的水平分量仅从飞行距离扣除。计算后加回拍摄时的大小 Yaw 原点位移。
- 生产者按控制快照中的 `cap_stamp` 查找同帧跟踪状态及相机历史，落点只写入同帧 AIM_STATE。规划滞后最新图像超过 200 ms 时恢复原始预览，不借用旧落点。CONTROL_REF 仍以 `control_stamp` 索引，曲线时间轴不变。
- 直播与回放均以已解码 JPEG 为准，仅当 AIM_STATE 与 IMAGE_JPEG 的 `mono_ns` 完全相等时绘制。录制器直接索引包头，`/seek` 按选中图像时间取不晚于它的最新样本，即使容差为零也能取到同帧 AIM_STATE。丢包或仅有容差内的历史样本时隐藏准星，后续控制包不参与匹配。
<!-- === [AI实现] 结束 === -->

## 传输与回放

- WebSocket `/ws` 的第一条客户端文本消息为令牌。服务器二进制消息每条一个 NVDB 包，文本消息为状态、指标和增量日志。HTTP 请求使用 X-NV-Token，公开健康检查除外。
- 每段目录形如 `YYYYMMDD_HHMMSS_adapter`，同秒重名时追加唯一后缀。data.nvrec 直接串接 NVDB 包。index.bin 每项 22 字节，格式 `<QHQI` 依次为 mono_ns、类型、文件偏移和整包长度。meta.json 存储帧数、字节数、时间范围、锁及完成标志。配置副本与上述文件同目录。
- GET /api/recordings 返回列表。以 /api/recordings/{id} 为前缀，GET /summary 返回帧时间、锚点和各通道计数。GET /seek?mono_ns=…&tolerance_ms=80 返回最近 JPEG 和以该帧为基准的最近先前通道包，等距优先过去帧。元数据、机器人状态和任务统计保持至更新。GET /curves?start=…&end=… 返回闭区间内的曲线包。两者均为连续 NVDB 包，按头长度解析。索引按通道和时间排序，不依赖包到达顺序。
- GET /download 下载原始数据，GET /snapshot 获取 YAML 快照，POST /lock?locked=true 切换锁，DELETE /api/recordings/{id} 删除已结束且未锁定的段。
- POST /api/process/{start|stop|restart} 和 /api/record/{start|stop} 控制进程和录制。GET /api/config/{config|hardware|config_sim|daemon} 返回 revision、schema、data、raw。PUT 同路径提交 revision 和 data 或 raw。GET /api/logs 下载日志。

<!-- [AI实现] -->
### AIM_STATE 滤波诊断字段

仅在模型有效时发送，旧录像可能没有这些字段。

- `imm_phase` 为 0 时处于三假设初始化，`imm_mu0`、`imm_mu1`、`imm_mu2` 用独热值标出当前输出假设（静止、正转、反转）。
- `imm_phase` 为 1 时三个值依次为平稳、平移机动、旋转机动的模式概率，和为 1。
- `model_nis` 为最近一次匹配的归一化新息平方，使用降权前的观测噪声，跟踪阶段按模式概率加权。
- `motion_cov_std` 为所选观测附加水平协方差迹的平方根，单位米，含姿态和同步误差。缺测时为 0。
