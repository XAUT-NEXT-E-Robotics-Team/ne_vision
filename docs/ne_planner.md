# ne_planner

`ne_vision::NePlanner` 的头文件位于 `ne_vision/include/ne_vision/planner/ne_planner.hpp`，实现位于 `ne_vision/src/ne_planner.cpp`。

规划器通过 `NeAutoAim` 注册为 `ne_planner` 任务，以 `WAIT_FOR_INTERVAL` 模式每 10ms 调用 `Plan()`，随自瞄任务启动和停止。

每次读取瞄准状态与机器人弹速，初始化预测器，并进行 IMU 状态和控制时间预测。`Plan()` 中的离散参考轨迹生成已移除；Isla 输出尚未接入，控制消息保持无效。

`predictTargetPose()` 保留任意时间输入的目标预测、弹道飞行时间迭代及角速度计算，弹道补偿最多迭代 5 次。

配置项为 `auto_aim.ne_planner.additional_predict_time`，单位秒；核心及实机配置保留 0.1，仿真保留 0.0。弹丸类型与枪口偏移仍读取 `hardware.muzzle`。

无目标或预测器不可用时发送无效控制消息。消息通过 `gimbal_control_ref` 通道发布。


`auto_aim.ne_planner.isla` 包含 Isla 初始化配置：`waypoint_num=20`、`waypoint_T=0.01`、`sample_num=20`、`w_p_yaw=1.0`、`w_p_pitch=1.0`、`w_a_yaw=0.000001`、`w_a_pitch=0.0000001`、`last_traj_valid_delta=0.1`。缺失参数使用 `NeIslaPlannerConfig_t` 的默认值。构造时创建 Isla 实例；当前 `Plan()` 尚未接入 Isla 输出。
