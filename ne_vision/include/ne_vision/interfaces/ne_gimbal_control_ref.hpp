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

#include <string>
#include <chrono>
// === [AI实现] 开始 ===
#include <Eigen/Core>
#include <optional>
// === [AI实现] 结束 ===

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

  struct
  {
    // 命中范围
    // 假设上述期望位置为原点
    // 角度为 -yaw_right_offset  ~ yaw_left_offset
    //       -pitch_down_offset ~ pitch_up_offset
    // 控制端跟踪误差以原点为中心，在上述矩形区域内理论可以打中
    // 否则就理论打不中
    // 恒正
    double yaw_left_offset;
    double yaw_right_offset;
    double pitch_up_offset;
    double pitch_down_offset;
  } reachable_range; // 可达范围，单位：弧度

  // 调试信息
  struct DebugInfo_t
  {
    // 调试信息：期望的yaw和pitch，理想值
    double yaw_des = 0.0;
    double pitch_des = 0.0;
    // === [AI实现] 开始 ===
    // 拍摄姿态下的模型落点，世界方向、大 Yaw 原点，仅供可视化。
    std::optional<Eigen::Vector3d> impact_point;
    bool impact_default_range = false;
    // === [AI实现] 结束 ===
  } debug_info;
};

} // namespace interfaces

} // namespace ne_vision
