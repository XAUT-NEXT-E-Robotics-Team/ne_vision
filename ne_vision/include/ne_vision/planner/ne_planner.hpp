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

#include <Eigen/src/Core/Matrix.h>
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

  // 计算可达范围
  // 火控使用，告诉电控跟踪偏差在多少内能打中
  // reachable_range_ylyrpdpt:
  // [yaw_left_offset, yaw_right_offset, pitch_down_offset, pitch_up_offset]
  bool
  computeReachableRange(const std::string&     aim_armor_id,
                        const Eigen::Vector4d& predicted_target_pose_xyzyaw,
                        Eigen::Vector4d&       reachable_range_ylyrpdpt);

  struct
  {
    // 额外预测时间
    double additional_predict_time = 0.0;

    // 枪口相对于云台中心的x轴偏移，单位米
    double muzzle_x_offset = 0.0;

    // === [AI实现] 开始 ===
    // 枪管安装与弹道静态偏置（弧度），仅作用于规划器期望发射角，不污染观测器与相机外参
    double muzzle_yaw_offset_rad = 0.0;
    double muzzle_pitch_offset_rad = 0.0;
    // === [AI实现] 结束 ===

    // 装甲板尺寸
    double armor_large_width = 0.0;
    double armor_large_height = 0.0;
    double armor_small_width = 0.0;
    double armor_small_height = 0.0;
    double armor_outpost_width = 0.0;
    double armor_outpost_height = 0.0;

    // 火控缩放倍率
    // 1.0表示不缩放，>1.0表示放大，<1.0表示缩小
    // 假如本来我认为装甲板1m宽，倍率设置为2.0，那么我就认为装甲板是2m宽
    // 注意：装甲板高是按照灯条高定义的，因此你需要进行高放大
    // yaw表示宽，pitch表示高
    double fire_control_scale_pitch = 1.5;
    double fire_control_scale_yaw = 1.0;

  } params_;

  interfaces::NeRobotState_t robot_state_i_;

  std::shared_ptr<NeIslaPlanner> isla_planner_sptr_;

  std::chrono::steady_clock::time_point last_operation_stamp_;

  YUKINO::BallisticModel bm_;

  std::string name_;
};

} // namespace ne_vision
