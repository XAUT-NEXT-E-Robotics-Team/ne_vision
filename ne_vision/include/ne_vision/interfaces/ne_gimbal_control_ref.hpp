///////////////////////////////////////////////////////////
//                                                       //
//                        .                 .:-:         //
//                       :-:              :-::           //
//                      -----          .:---.            //
//                    .-------.     .:-----:             //
//                   :---------. .:-------.              //
//                  :--------------------.               //
//                ---------------------                  //
//               .-------:. :---------:                  //
//              :-----:.     .-------.                   //
//             .:---:         .-----.                    //
//            .:-:.             :-:                      //
//          .-:.                 .                       //
//         .:                                            //
//                                                       //
//    ███╗   ██╗███████╗██╗  ██╗████████╗    ███████╗    //
//    ████╗  ██║██╔════╝╚██╗██╔╝╚══██╔══╝    ██╔════╝    //
//    ██╔██╗ ██║█████╗   ╚███╔╝    ██║       █████╗      //
//    ██║╚██╗██║██╔══╝   ██╔██╗    ██║       ██╔══╝      //
//    ██║ ╚████║███████╗██╔╝ ██╗   ██║       ███████╗    //
//    ╚═╝  ╚═══╝╚══════╝╚═╝  ╚═╝   ╚═╝       ╚══════╝    //
//                                                       //
///////////////////////////////////////////////////////////
//                                                       //
// Copyright (c) 2026 XAUT NEXT-E. All Rights Reserved.  //
// Author: ziyedeyuu@163.com (Zhaoyu Chen)               //
// License: GPL License                                  //
//                                                       //
///////////////////////////////////////////////////////////

// Description:
// 云台控制参考值
// 自瞄算法部分的最后一步

#pragma once

#include "ne_vision/interfaces/ne_imu_data.hpp"
#include <string>
#include <chrono>
#include <vector>

namespace ne_vision
{

namespace interfaces
{

struct NeGimbalControlRef_t
{
  // 拍摄时间，用于可视化对齐
  std::chrono::steady_clock::time_point cap_stamp;

  // 控制时间：期望的云台位姿是哪个时间点的
  std::chrono::steady_clock::time_point control_stamp;

  // 目标装甲板ID
  std::string armor_id = "NULL";

  // 目标有效性
  bool valid = false;

  // 参考目标值（发给电控）
  double yaw_ref = 0.0;
  double pitch_ref = 0.0;
  double yaw_v_ref = 0.0;
  double pitch_v_ref = 0.0;

  // 保存一些数据，用于可视化调试
  struct debug_t
  {
    double step; // 预测步长

    // MPC规划后局部轨迹：位置速度，yaw pitch
    std::vector<Eigen::Vector4d> traj_after_mpc_yp;
    // MPC规划前局部轨迹：位置速度，yaw pitch
    std::vector<Eigen::Vector4d> traj_befor_mpc_yp;

    // 落点预测信息
    Eigen::Vector3d desired_impact_point;   // 期望落点（不考虑云台能力）
    Eigen::Vector3d planned_impact_point;   // 规划落点（考虑云台能力）
    Eigen::Vector3d predicted_impact_point; // 预测落点（IMU状态预测后计算落点）

    // IMU数据
    interfaces::NeImuData_t predicted_imu_data; // 状态预测后的IMU数据
  } debug;
};

} // namespace interfaces

} // namespace ne_vision
