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
//
// 目标（装甲板）的轨迹
//
// tracker_3d >=> [ne_aim_tra] >=> planner

#pragma once

#include <vector>
#include <memory>

#include <Eigen/Core> // [AI实现] 使用公开头文件，消除包含次序依赖

#include "types/ne_aim_predictor.hpp"
#include "ne_vision/interfaces/ne_imu_data.hpp"

namespace ne_vision
{
namespace interfaces
{
struct NeAimState_t
{
  std::chrono::steady_clock::time_point cap_stamp; // 拍摄时间 用于对齐

  // === [AI实现] 开始 ===
  // 同步器越界时会返回端点，只有拍摄时刻的样本才能用于图像叠加。
  NeImuData_t cap_imu_data{};
  bool        has_cap_imu = false;
  // === [AI实现] 结束 ===

  // 是否有目标，用来判断
  bool has_target = false;

  std::string armor_id = "NULL";

  // 使用 shared_ptr 保证预测器的多态生命周期，以及在 channel (消息队列)
  // 被线程间传递时的安全拷贝与销毁机制
  std::shared_ptr<NeAimPredictorBase> aim_predictor;

  struct
  {
    // 当已知装甲板时，中心和半径可以计算出来
    // 当装甲板为四个时，为普通车
    // 当装甲板为三个时，为前哨站
    std::vector<Eigen::Vector4d> all_armors;  // x y z yaw
    double                       model_dis;   // 目标距离
    double                       model_yaw;   // 模型yaw
    double                       model_omega; // 模型角速度
    // === [AI实现] 开始 ===
    int imm_phase = 0;
    double imm_mu0 = 0, imm_mu1 = 0, imm_mu2 = 0;
    double model_nis = 0;
    double motion_cov_std = 0;
    // === [AI实现] 结束 ===
  } debug;
};
} // namespace interfaces
} // namespace ne_vision
