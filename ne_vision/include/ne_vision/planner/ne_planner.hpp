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
// 目标预测与弹道补偿规划器

#pragma once

#include <memory>
#include <string>
#include <Eigen/Core>

#include "ne_vision/interfaces/types/ne_aim_predictor.hpp"
#include "ne_vision/interfaces/ne_imu_data.hpp"
#include "ne_vision/interfaces/ne_robot_state.hpp"
#include "ne_vision/ballistic_compensation/ballistic_slove.hpp"
#include "ne_vision/planner/ne_isla_planner.hpp"

namespace ne_vision
{

class NePlanner final
{

public:
  NePlanner(std::string name);
  ~NePlanner() = default;

  // 规划，任务调用这个
  void Plan();

  std::string GetName() const { return name_; }

private:
  // 迭代弹道补偿和预测
  // 用于根据预测时间dt，获取结果yaw pitch
  bool predictTargetPose(
      const std::shared_ptr<interfaces::NeAimPredictorBase>& predictor,
      double                                                 extra_dt,
      const interfaces::NeImuData_t&                         imu_data,
      Eigen::Array4d&                                        target_xyzyaw_out,
      Eigen::Array4d& target_angle_and_angular_v_out);

  // 用来计算落点
  bool computeImpactPoint(const double     yaw,
                          const double     pitch,
                          const double     dis,
                          Eigen::Vector3d& impact_point);

  struct
  {
    // 额外预测时间
    double additional_predict_time = 0.0;

    // 枪口相对于云台中心的x轴偏移，单位米
    double muzzle_x_offset = 0.0;
  } params_;

  interfaces::NeRobotState_t robot_state_i_;

  std::shared_ptr<NeIslaPlanner> isla_planner_sptr_;

  std::chrono::steady_clock::time_point last_operation_stamp_;

  YUKINO::BallisticModel bm_;

  std::string name_;
};

} // namespace ne_vision
