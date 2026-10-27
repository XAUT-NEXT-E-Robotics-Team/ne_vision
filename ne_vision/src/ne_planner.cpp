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

#include "ne_vision/planner/ne_planner.hpp"

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "ne_vision/ballistic_compensation/model_param.hpp"
#include "ne_vision/interfaces/ne_imu_data.hpp"

#include "ne_vision/utils/ne_debug.hpp"
#include "ne_vision/utils/ne_math.hpp"
#include "ne_vision/utils/ne_log.hpp"
#include "ne_vision/utils/ne_param.hpp"

#include "ne_vision/interfaces/ne_gimbal_control_ref.hpp"
#include "ne_vision/interfaces/ne_aim_state.hpp"

#include "ne_vision/ne_channals.hpp"
#include "ne_vision/ballistic_compensation/ballistic_slove.hpp"

namespace ne_vision
{

NePlanner::NePlanner(std::string name) : name_(std::move(name))
{
  // 读取弹丸类型并新建弹道补偿
  auto b_type =
      NV_PARAM["hardware"]["muzzle"]["ball_type"].as<std::string>("small");

  NV_ASSERT((b_type == "small" || b_type == "large") &&
            "Invalid ball type in config: must be 'small' or 'large'");

  NV_INFO("Ball type: %s", b_type.c_str());
  Com_ptr_->ball_type = b_type;
  bm_.judgeK1();

  // 读取参数
  auto param_node = NV_PARAM["auto_aim"]["ne_planner"];
  // gimbal到muzzle的x轴偏移
  params_.muzzle_x_offset =
      NV_PARAM["hardware"]["muzzle"]["gimbal_to_muzzle"]["t"]["x"].as<double>(
          0.0);

  // 额外预测时间
  params_.additional_predict_time =
      param_node["additional_predict_time"].as<double>(0.0);

  // Isla 规划器初始化；默认值统一使用配置结构体的定义；包括参数检查
  auto                  isla_node = param_node["isla"];
  NeIslaPlannerConfig_t config;
  config.waypoint_num =
      isla_node["waypoint_num"].as<unsigned int>(config.waypoint_num);
  config.waypoint_T = isla_node["waypoint_T"].as<double>(config.waypoint_T);
  config.sample_num =
      isla_node["sample_num"].as<unsigned int>(config.sample_num);
  config.w_p_yaw = isla_node["w_p_yaw"].as<double>(config.w_p_yaw);
  config.w_p_pitch = isla_node["w_p_pitch"].as<double>(config.w_p_pitch);
  config.w_a_yaw = isla_node["w_a_yaw"].as<double>(config.w_a_yaw);
  config.w_a_pitch = isla_node["w_a_pitch"].as<double>(config.w_a_pitch);
  config.last_traj_valid_delta = isla_node["last_traj_valid_delta"].as<double>(
      config.last_traj_valid_delta);
  NV_ASSERT(config.waypoint_num >= 2 && std::isfinite(config.waypoint_T) &&
            config.waypoint_T > 0.0 &&
            std::isfinite(config.last_traj_valid_delta) &&
            config.last_traj_valid_delta >= 0.0 &&
            config.last_traj_valid_delta <= config.GetMaxTime() &&
            "Invalid ne_planner Isla time parameters");
  for (double weight :
       {config.w_p_yaw, config.w_p_pitch, config.w_a_yaw, config.w_a_pitch})
    NV_ASSERT(std::isfinite(weight) && weight > 0.0 &&
              "Invalid ne_planner Isla weights");
  isla_planner_sptr_ = std::make_shared<NeIslaPlanner>(config);

  // 初始化时间戳
  last_operation_stamp_ = std::chrono::steady_clock::now();
}

void NePlanner::Plan()
{
  interfaces::NeAimState_t aim_state_i;

  if (!NV_CHANNELS.aim_state_sPtr()->Receive(aim_state_i))
  {
    NV_WARN("Waiting for aim state...");
    isla_planner_sptr_->ResetLastSpline();
    return;
  }

  // 读取机器人状态（主要获取弹速）
  if (!NV_CHANNELS.robot_state_sPtr()->Receive(robot_state_i_))
  {
    NV_WARN("Waiting for robot state...");
    isla_planner_sptr_->ResetLastSpline();
    return;
  }

  // 创建消息，并填写最基本的内容
  interfaces::NeGimbalControlRef_t gimbal_control_ref_o;
  gimbal_control_ref_o.cap_stamp = aim_state_i.cap_stamp;
  gimbal_control_ref_o.valid = false;
  gimbal_control_ref_o.armor_id = "NULL";

  // 确保安全，实则无用
  gimbal_control_ref_o.yaw_ref = 0;
  gimbal_control_ref_o.pitch_ref = 0;

  // 如果没有目标，就不规划了
  if (aim_state_i.has_target == false)
  {
    // 即使没了目标也必须发消息
    NV_CHANNELS.gimbal_control_ref_sPtr()->Transmit(gimbal_control_ref_o);
    isla_planner_sptr_->ResetLastSpline();
    return;
  };

  if (!aim_state_i.aim_predictor)
  {
    // 虽然是异常情况，也不要停止发消息
    NV_CHANNELS.gimbal_control_ref_sPtr()->Transmit(gimbal_control_ref_o);
    NV_WARN("Aim predictor is null, cannot plan");
    isla_planner_sptr_->ResetLastSpline();
    return;
  }

  // 初始化即进行进行预测，将时间从cap_stamp推到最新IMU时间（不是当前时间）
  // 这里会更新预测器内部的IMU时间戳记录
  if (!aim_state_i.aim_predictor->Init())
  {
    // 虽然是异常情况，也不要停止发消息
    NV_WARN("Aim predictor initialization failed");
    NV_CHANNELS.gimbal_control_ref_sPtr()->Transmit(gimbal_control_ref_o);
    isla_planner_sptr_->ResetLastSpline();
    return;
  }

  // 时序说明：见文档

  // 1. 基础预测时间 = 假设弹丸能够瞬间到达，需要预测的时间
  //    = 现在时间 - 最新IMU + 该任务执行时间 + 额外预测时间
  // TODO: 该任务执行时间是否需要考虑
  double imu_to_now_time =
      std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                    aim_state_i.aim_predictor->GetImuStamp())
          .count();
  double base_dt = imu_to_now_time + params_.additional_predict_time;

  // TODO: 接入 Isla 规划结果后填写控制参考值。

  // 2. 初始化期望轨迹函数
  // 已经不需要使用角速度了，这里没有删掉
  auto imu_data = aim_state_i.aim_predictor->GetNewestImuData();
  auto ref_traj_func = [&](double t) -> Eigen::Vector2d {
    Eigen::Array4d target_xyzyaw;
    Eigen::Array4d target_angle_and_angular_v;
    if (!predictTargetPose(aim_state_i.aim_predictor,
                           t + base_dt,
                           imu_data,
                           target_xyzyaw,
                           target_angle_and_angular_v))
    {
      return Eigen::Vector2d(0.0, 0.0);
    }
    return target_angle_and_angular_v.head<2>();
  };
  // 保存期望轨迹第一个值用于调试
  Eigen::Vector2d first_des = ref_traj_func(0.0);

  // 3. 准备参数
  // 默认状态顺序：[yaw, yaw角速度, pitch, pitch角速度]。
  const auto   quat = imu_data.quat.normalized();
  const double yaw = math::QuaternionToYaw(quat);
  const double pitch = math::QuaternionToPitch(quat);

  const auto euler_rates =
      math::BodyAngularVelocityToEulerRates(quat, imu_data.gyro);
  Eigen::Vector4d default_state;
  default_state << yaw, euler_rates.z(), pitch, euler_rates.y();

  // 本次预期操作时刻：IMU 时间戳 + 预测时间（秒）
  const std::chrono::steady_clock::time_point this_op_stamp =
      aim_state_i.aim_predictor->GetImuStamp() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(base_dt));
  double this_last_delta =
      std::chrono::duration<double>(this_op_stamp - last_operation_stamp_)
          .count();
  last_operation_stamp_ = this_op_stamp;

  // 4. 进行规划
  NeIslaPlannerTraj_t res_traj;

  bool is_ok = isla_planner_sptr_->Plan(
      ref_traj_func, this_last_delta, default_state, res_traj);

  if (is_ok)
  {
    gimbal_control_ref_o.valid = true;
    NeIslaPlannerTraj_t::State_t state;
    res_traj.GetState(0, state);
    gimbal_control_ref_o.yaw_ref = state.p_yaw;
    gimbal_control_ref_o.pitch_ref = state.p_pitch;
    gimbal_control_ref_o.yaw_v_ref = state.v_yaw;
    gimbal_control_ref_o.pitch_v_ref = state.v_pitch;

    gimbal_control_ref_o.armor_id = aim_state_i.armor_id;
  }
  else
  {
    gimbal_control_ref_o.valid = false;
    NV_WARN("Isla planner failed");
  }
  // 填时间
  gimbal_control_ref_o.control_stamp = this_op_stamp;

  // 填调试
  gimbal_control_ref_o.debug_info.yaw_des = first_des[0];
  gimbal_control_ref_o.debug_info.pitch_des = first_des[1];

  // 发消息
  gimbal_control_ref_o.armor_id = aim_state_i.armor_id;
  // 尚未生成控制参考值，保持 valid = false。
  NV_CHANNELS.gimbal_control_ref_sPtr()->Transmit(gimbal_control_ref_o);
}

bool NePlanner::predictTargetPose(
    const std::shared_ptr<interfaces::NeAimPredictorBase>& predictor,
    double                                                 extra_dt,
    const interfaces::NeImuData_t&                         imu_data,
    Eigen::Array4d&                                        target_xyzyaw_out,
    Eigen::Array4d& target_angle_and_angular_v_out)
{
  if (!predictor)
  {
    NV_ERROR("Failed to predict target pose: stage=null_predictor, "
             "extra_dt={:.6f}s", extra_dt);
    return false;
  }

  auto calculatePose = [&](double           delta_t,
                           Eigen::Vector3d& target_pos,
                           Eigen::Vector3d& target_vel,
                           double&          yaw,
                           double&          pitch) {
    double fly_time = 0.0;

    // 设置弹速
    // NJQ你全局指针几个意思啊
    NV_ASSERT(Com_ptr_ && "Com_ptr_ is null, cannot set bullet speed");
    Com_ptr_->muzzle_v = robot_state_i_.bullet_speed;

    for (int i = 0; i < 5; ++i)
    {
      predictor->Predict(
          delta_t + fly_time, imu_data, target_pos, yaw, target_vel);

      double distance = std::hypot(target_pos.x(), target_pos.y());
      double height = target_pos.z();

      double cur_pitch = 0.0;
      // 输出失败阶段及定位弹道异常所需的输入。
      const auto logFailure = [&](const char* stage) {
        NV_ERROR("Failed to predict target pose: stage={}, extra_dt={:.6f}s, "
                 "iteration={}, fly_time={:.6f}s, target=({:.6g}, {:.6g}, {:.6g})m, "
                 "distance={:.6g}m, pitch={:.6g}rad, bullet_speed={:.6g}m/s, "
                 "K1={:.6g}, muzzle_x_offset={:.6g}m",
                 stage, extra_dt, i, fly_time,
                 target_pos.x(), target_pos.y(), target_pos.z(),
                 distance, cur_pitch, Com_ptr_->muzzle_v, Com_ptr_->K1,
                 params_.muzzle_x_offset);
      };
      if (!bm_.Cal_TargetposPitch(
              distance, height, params_.muzzle_x_offset, 0.0, cur_pitch))
      {
        logFailure("pitch_solver");
        return false;
      }

      double new_fly_time = 0.0;
      if (!bm_.get_ft(distance, cur_pitch, new_fly_time))
      {
        logFailure("flight_time_solver");
        return false;
      }

      pitch = cur_pitch;

      if (std::abs(new_fly_time - fly_time) < 1e-3)
        break;

      fly_time = new_fly_time;
    }
    return true;
  };

  Eigen::Vector3d target_pos;
  Eigen::Vector3d target_vel;
  double          yaw = 0.0;
  double          pitch = 0.0;
  if (!calculatePose(extra_dt, target_pos, target_vel, yaw, pitch))
    return false;

  // 输出顺序: [x, y, z, yaw]
  target_xyzyaw_out << target_pos.x(), target_pos.y(), target_pos.z(), yaw;

  double distance2 =
      target_pos.x() * target_pos.x() + target_pos.y() * target_pos.y();
  double distance = std::sqrt(distance2);

  double yaw_v = 0.0;
  double pitch_v = 0.0;
  if (distance2 > 1e-5)
  {
    yaw_v =
        (target_pos.x() * target_vel.y() - target_pos.y() * target_vel.x()) /
        distance2;
    double distance3d2 = distance2 + target_pos.z() * target_pos.z();
    double distance_v =
        (target_pos.x() * target_vel.x() + target_pos.y() * target_vel.y()) /
        distance;
    pitch_v =
        (distance * target_vel.z() - target_pos.z() * distance_v) / distance3d2;
  }

  // 输出顺序: [yaw, pitch, yaw_v, pitch_v]
  target_angle_and_angular_v_out << yaw, pitch, yaw_v, pitch_v;
  return true;
}

bool NePlanner::computeImpactPoint(const double     yaw,
                                   const double     pitch,
                                   const double     dis,
                                   Eigen::Vector3d& impact_point)
{
  Com_ptr_->muzzle_v = robot_state_i_.bullet_speed;
  double height = 0.0;
  if (!bm_.Cal_OssneHeight(dis, pitch, height))
    return false;

  impact_point.x() = dis * cos(yaw);
  impact_point.y() = dis * sin(yaw);
  impact_point.z() = height;
  return true;
}

} // namespace ne_vision
