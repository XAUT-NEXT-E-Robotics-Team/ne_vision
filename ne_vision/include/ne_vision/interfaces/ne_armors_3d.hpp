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
// ne_tracker_2d >=> [ne_armors_3d] >=> ne_observer_3d
//

#pragma once

#include <chrono>
#include <vector>
#include "ne_vision/utils/ne_translation.hpp"
#include "Eigen/Dense"

#include "ne_vision/utils/ne_math.hpp"

#include "ne_imu_data.hpp"

namespace ne_vision
{
namespace interfaces
{

struct NeArmors3D_t
{
  // stamp after matching with IMU data.
  std::chrono::steady_clock::time_point cap_stamp;

  // 如果没有识别到这里给NULL
  std::string aim_id;

  // 无论是否识别到这里都有效
  NeImuData_t   imu_data;         // 观测时刻最近的IMU数据，主要用来后续预测补偿
  NeTranslation gimbal_to_camera; // 云台到相机的位姿
  struct Armor3D_t
  {
    // Pose from IMU
    Eigen::Vector3d    t;
    Eigen::Quaterniond q;
    double             yaw;
    Eigen::Matrix4d    cov;
    // === [AI实现] 开始 ===
    // 保留运动补偿前的静态观测方差。零表示旧数据未提供该字段。
    double static_z_var = 0;
    double static_rad_var = 0;
    double motion_cov_std = 0; // 附加水平标准差，单位米

    // [AI实现] 旋转目标的半径主要由水平切向（垂直视线方向）高精度观测约束，
    // 按垂直视线方向投影可避免远距深度方差 (d^4) 失真导致 5m 半径时间常数塌缩。
    double RadialVariance(const Eigen::Matrix4d& covariance) const
    {
      if (t.head<2>().squaredNorm() < 1e-12)
        return covariance(1, 1);
      const Eigen::Vector2d u = t.head<2>().normalized();
      const Eigen::Vector2d u_lat(-u.y(), u.x());
      return u_lat.dot(covariance.topLeftCorner<2, 2>() * u_lat);
    }
    // === [AI实现] 结束 ===
  };

  // 请优先根据这个数组大小是否为空判断是否识别到
  std::vector<Armor3D_t> armors;
};

} // namespace interfaces
} // namespace ne_vision
