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

  // 调试信息
  struct DebugInfo_t
  {
    // 调试信息：期望的yaw和pitch，理想值
    double yaw_des = 0.0;
    double pitch_des = 0.0;
  } debug_info;
};

} // namespace interfaces

} // namespace ne_vision
