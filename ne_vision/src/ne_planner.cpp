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
#include <utility>

#include "ne_vision/ballistic_compensation/model_param.hpp"
#include "ne_vision/ballistic_compensation/ballistic_slove.hpp"

#include "ne_vision/utils/ne_debug.hpp"
#include "ne_vision/utils/ne_math.hpp"
#include "ne_vision/utils/ne_log.hpp"
#include "ne_vision/utils/ne_param.hpp"

#include "ne_vision/interfaces/ne_imu_data.hpp"
#include "ne_vision/interfaces/ne_gimbal_control_ref.hpp"
#include "ne_vision/interfaces/ne_aim_state.hpp"

#include "ne_vision/ne_channals.hpp"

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

  // === [AI实现] 开始 ===
  // 枪管安装与弹道静态偏置（YAML 单位为度，内部转为弧度）
  const double muzzle_yaw_offset_deg =
      param_node["muzzle_yaw_offset_deg"].as<double>(0.0);
  const double muzzle_pitch_offset_deg =
      param_node["muzzle_pitch_offset_deg"].as<double>(0.0);
  NV_ASSERT(std::isfinite(muzzle_yaw_offset_deg) &&
            std::isfinite(muzzle_pitch_offset_deg) &&
            "Invalid muzzle static offset angles");
  params_.muzzle_yaw_offset_rad = muzzle_yaw_offset_deg * M_PI / 180.0;
  params_.muzzle_pitch_offset_rad = muzzle_pitch_offset_deg * M_PI / 180.0;
  // === [AI实现] 结束 ===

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

  // 获取装甲板尺寸参数。
  auto armor_node = NV_PARAM["rm"]["armor"];
  params_.armor_large_width =
      armor_node["large"]["width"].as<double>(params_.armor_large_width);
  params_.armor_large_height =
      armor_node["large"]["height"].as<double>(params_.armor_large_height);
  params_.armor_small_width =
      armor_node["small"]["width"].as<double>(params_.armor_small_width);
  params_.armor_small_height =
      armor_node["small"]["height"].as<double>(params_.armor_small_height);
  params_.armor_outpost_width =
      armor_node["outpost"]["width"].as<double>(params_.armor_outpost_width);
  params_.armor_outpost_height =
      armor_node["outpost"]["height"].as<double>(params_.armor_outpost_height);

  // 火控缩放倍率：yaw 对应宽度，pitch 对应高度。
  params_.fire_control_scale_pitch =
      param_node["fire_control_scale_pitch"].as<double>(
          params_.fire_control_scale_pitch);
  params_.fire_control_scale_yaw =
      param_node["fire_control_scale_yaw"].as<double>(
          params_.fire_control_scale_yaw);

  // 配置参数在初始化时统一检查，不在每次计算可达范围时重复检查。
  for (double scale :
       {params_.fire_control_scale_yaw, params_.fire_control_scale_pitch})
    NV_ASSERT(std::isfinite(scale) && scale >= 0.0 &&
              "Invalid fire control scale");
  for (double width : {params_.armor_large_width,
                       params_.armor_small_width,
                       params_.armor_outpost_width})
    NV_ASSERT(std::isfinite(width) && width > 0.0 &&
              std::isfinite(width * params_.fire_control_scale_yaw * 0.5) &&
              "Invalid armor width or scaled width");
  for (double height : {params_.armor_large_height,
                        params_.armor_small_height,
                        params_.armor_outpost_height})
    NV_ASSERT(std::isfinite(height) && height > 0.0 &&
              std::isfinite(height * params_.fire_control_scale_pitch * 0.5) &&
              "Invalid armor height or scaled height");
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
  // 提前退出时也保留无效参考的生成时刻；正常路径仍使用原来的 this_op_stamp。
  gimbal_control_ref_o.control_stamp = std::chrono::steady_clock::now();
  gimbal_control_ref_o.valid = false;
  gimbal_control_ref_o.armor_id = "NULL";

  // 确保安全，实则无用
  gimbal_control_ref_o.yaw_ref = 0;
  gimbal_control_ref_o.pitch_ref = 0;

  // === [AI实现] 开始 ===
  // 只使用本图像的姿态。预测仅提供水平距离，不以规划时的姿态代替拍摄姿态。
  auto publish = [&](std::optional<double> range = std::nullopt) {
    const auto& cap = aim_state_i.cap_imu_data;
    const double dis = range.value_or(3.0);
    if (aim_state_i.has_cap_imu && cap.receive_stamp == aim_state_i.cap_stamp &&
        std::isfinite(dis) && dis > 0.2 && robot_state_i_.bullet_speed > 1.0 &&
        std::isfinite(robot_state_i_.bullet_speed) &&
        cap.quat.coeffs().allFinite() && cap.quat.squaredNorm() > 1e-12)
    {
      const auto q = cap.quat.normalized();
      const double yaw = math::WrapToPi(math::QuaternionToYaw(q) -
                                        params_.muzzle_yaw_offset_rad);
      const double pitch = math::QuaternionToPitch(q) -
                           params_.muzzle_pitch_offset_rad;
      Eigen::Vector3d point;
      if (computeImpactPoint(yaw, pitch, dis, point))
      {
        point += cap.SmallYawOriginOffset();
        if (point.allFinite())
        {
          auto& debug = gimbal_control_ref_o.debug_info;
          debug.impact_point = point;
          debug.impact_default_range = !range.has_value();
        }
      }
    }
    NV_CHANNELS.gimbal_control_ref_sPtr()->Transmit(gimbal_control_ref_o);
  };
  // === [AI实现] 结束 ===

  // 如果没有目标，就不规划了
  if (aim_state_i.has_target == false)
  {
    // 即使没了目标也必须发消息
    publish(); // [AI实现]
    isla_planner_sptr_->ResetLastSpline();
    return;
  };

  if (!aim_state_i.aim_predictor)
  {
    // 虽然是异常情况，也不要停止发消息
    publish(); // [AI实现]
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
    publish(); // [AI实现]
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
  auto            imu_data = aim_state_i.aim_predictor->GetNewestImuData();
  Eigen::Vector4d predicted_target_pos_xyzyaw = Eigen::Vector4d::Zero();
  Eigen::Vector2d predicted_target_angle_yp = Eigen::Vector2d::Zero();
  bool            predicted_target_valid = false;
  auto            ref_traj_func = [&](double t) -> Eigen::Vector2d {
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
    // 缓存本次发射对应的预测目标位置与角度。
    if (t == 0.0 && !predicted_target_valid &&
        target_xyzyaw.head<3>().isFinite().all())
    {
      predicted_target_pos_xyzyaw = target_xyzyaw;
      predicted_target_angle_yp = target_angle_and_angular_v.head<2>();
      predicted_target_valid = true;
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

    // 计算可达范围
    Eigen::Vector4d reachable_range_ylyrpdpt;
    if (!computeReachableRange(aim_state_i.armor_id,
                               predicted_target_pos_xyzyaw,
                               reachable_range_ylyrpdpt))
    {
      NV_WARN("Failed to compute reachable range");
      gimbal_control_ref_o.valid = false;
    }
    else
    {
      // 根据当前参考，得到真正的可达范围
      // 注意reachable_range_ylyrpdpt是相对于理想轨迹desire的
      // 但是实际参考值是规划结果，因此有区别，需要做一次平移

      const double yaw_ref_desire_offset = math::WrapToPi(
          gimbal_control_ref_o.yaw_ref - predicted_target_angle_yp[0]);
      const double pitch_ref_desire_offset =
          gimbal_control_ref_o.pitch_ref - predicted_target_angle_yp[1];

      gimbal_control_ref_o.reachable_range.yaw_left_offset =
          reachable_range_ylyrpdpt[0] - yaw_ref_desire_offset;
      gimbal_control_ref_o.reachable_range.yaw_right_offset =
          reachable_range_ylyrpdpt[1] + yaw_ref_desire_offset;
      gimbal_control_ref_o.reachable_range.pitch_down_offset =
          reachable_range_ylyrpdpt[2] - pitch_ref_desire_offset;
      gimbal_control_ref_o.reachable_range.pitch_up_offset =
          reachable_range_ylyrpdpt[3] + pitch_ref_desire_offset;
    }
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
  // === [AI实现] 开始 ===
  if (predicted_target_valid)
    publish(std::hypot(predicted_target_pos_xyzyaw.x(),
                       predicted_target_pos_xyzyaw.y()));
  else
    publish();
  // === [AI实现] 结束 ===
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
             "extra_dt={:.6f}s",
             extra_dt);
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
        NV_ERROR(
            "Failed to predict target pose: stage={}, extra_dt={:.6f}s, "
            "iteration={}, fly_time={:.6f}s, target=({:.6g}, {:.6g}, {:.6g})m, "
            "distance={:.6g}m, pitch={:.6g}rad, bullet_speed={:.6g}m/s, "
            "K1={:.6g}, muzzle_x_offset={:.6g}m",
            stage,
            extra_dt,
            i,
            fly_time,
            target_pos.x(),
            target_pos.y(),
            target_pos.z(),
            distance,
            cur_pitch,
            Com_ptr_->muzzle_v,
            Com_ptr_->K1,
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

  // === [AI实现] 开始 ===
  // 叠加枪管安装与弹道静态偏置，保持观测器世界系与相机外参纯粹几何准确
  const double yaw_with_offset =
      math::WrapToPi(yaw + params_.muzzle_yaw_offset_rad);
  const double pitch_with_offset = pitch + params_.muzzle_pitch_offset_rad;
  // 输出顺序: [yaw, pitch, yaw_v, pitch_v]
  target_angle_and_angular_v_out << yaw_with_offset, pitch_with_offset, yaw_v,
      pitch_v;
  // === [AI实现] 结束 ===
  return true;
}

bool NePlanner::computeReachableRange(
    const std::string&     aim_armor_id,
    const Eigen::Vector4d& predicted_target_pose_xyzyaw,
    Eigen::Vector4d&       reachable_range_ylyrpdpt)
{
  // 输出为左、右、下、上四个方向的非负偏移幅度，单位 rad。
  // 无效输入保留零范围，避免产生 NaN 或扩大击打区域。
  reachable_range_ylyrpdpt.setZero();
  if (!predicted_target_pose_xyzyaw.allFinite())
  {
    NV_ERROR("Invalid predicted target pose: ({}, {}, {}, {})",
             predicted_target_pose_xyzyaw.x(),
             predicted_target_pose_xyzyaw.y(),
             predicted_target_pose_xyzyaw.z(),
             predicted_target_pose_xyzyaw.w());
    return false;
  }

  // 1. 根据装甲板 ID 获取大、小或前哨站装甲板的尺寸。
  double     width = params_.armor_small_width;
  double     height = params_.armor_small_height;
  const auto armor_type = GetArmorTypeFromId(aim_armor_id);
  if (armor_type == "large")
  {
    width = params_.armor_large_width;
    height = params_.armor_large_height;
  }
  else if (armor_type == "outpost")
  {
    width = params_.armor_outpost_width;
    height = params_.armor_outpost_height;
  }
  else
  {
    double width = params_.armor_small_width;
    double height = params_.armor_small_height;
  }

  // 2. 根据火控缩放倍率调整尺寸：yaw 缩放宽度，pitch 缩放高度。
  const double half_width = width * params_.fire_control_scale_yaw * 0.5;
  const double half_height = height * params_.fire_control_scale_pitch * 0.5;

  // 3. 根据预测中心、装甲板 yaw 和固定安装 pitch，计算四个角点的坐标。
  // 同时计算中心的几何视线角，作为后续角度偏差的零点。
  const Eigen::Vector3d center = predicted_target_pose_xyzyaw.head<3>();
  const double          center_distance = std::hypot(center.x(), center.y());
  if (center_distance < 1e-9)
  {

    NV_ERROR("Predicted target position is too close to origin: ({:.6g}, "
             "{:.6g}, {:.6g})",
             center.x(),
             center.y(),
             center.z());

    return false; // 距离过近，无法计算可达范围
  }
  // 这个不是弹道补偿后的角度，而是几何角度，用于计算角点偏差。
  const double center_yaw = std::atan2(center.y(), center.x());
  const double center_pitch = std::atan2(center.z(), center_distance);

  // 定义ARMOR系： X 为法向，Y 为宽度，Z 为高度；
  // 创建ARMOR系到IMU系的变换：顺序RPY，这里先构建旋转，后续变换时直接 + 中心
  const Eigen::Quaterniond rotation = math::EulerToQuaternion(
      0.0, GetPitchFromId(aim_armor_id), predicted_target_pose_xyzyaw[3]);
  Eigen::Vector4d range = Eigen::Vector4d::Zero();
  for (double width_sign : {-1.0, 1.0})
  {
    for (double height_sign : {-1.0, 1.0})
    {
      // 变换得到角点和其距离
      const Eigen::Vector3d corner =
          center + rotation * Eigen::Vector3d(0.0,
                                              width_sign * half_width,
                                              height_sign * half_height);
      const double corner_distance = std::hypot(corner.x(), corner.y());
      if (!corner.allFinite() || corner_distance < 1e-9)
      {
        NV_ERROR("Invalid corner position: ({:.6g}, {:.6g}, {:.6g})",
                 corner.x(),
                 corner.y(),
                 corner.z());
        return false;
      }

      // 4. 用极坐标计算角点相对中心的角度偏差，并取各方向的最大范围（求并）。
      // 中心已做弹道补偿；角点共用中心补偿量，这里只计算几何角度差。
      // 几何 yaw 向左为正、仰角向上为正；yaw 差归一化以处理跨越 ±pi。
      const double yaw_offset =
          math::WrapToPi(std::atan2(corner.y(), corner.x()) - center_yaw);
      const double pitch_offset =
          std::atan2(corner.z(), corner_distance) - center_pitch;

      // 各方向独立取最大偏差，形成四角投影的外包矩形，不对角点再做弹道补偿。
      if (yaw_offset > range[0])
        range[0] = yaw_offset;
      if (-yaw_offset > range[1])
        range[1] = -yaw_offset;
      if (-pitch_offset > range[2])
        range[2] = -pitch_offset;
      if (pitch_offset > range[3])
        range[3] = pitch_offset;
    }
  }
  reachable_range_ylyrpdpt = range;

  return true;
}

bool NePlanner::computeImpactPoint(const double     yaw,
                                   const double     pitch,
                                   const double     dis,
                                   Eigen::Vector3d& impact_point)
{
  // === [AI实现] 开始 ===
  // 与 Cal_TargetposPitch 互逆：云台下俯为正，弹道上仰为正。
  // 枪口前伸仅缩短飞行距离，水平坐标仍从小 Yaw 原点量起。
  const double flight = dis - std::cos(pitch) * params_.muzzle_x_offset;
  if (!(flight > 0.0) || std::cos(pitch) <= 0.0)
    return false;
  Com_ptr_->muzzle_v = robot_state_i_.bullet_speed;
  double height = 0.0;
  if (!bm_.Cal_OssneHeight(flight, -pitch, height))
    return false;
  // === [AI实现] 结束 ===

  impact_point.x() = dis * cos(yaw);
  impact_point.y() = dis * sin(yaw);
  impact_point.z() = height;
  return true;
}

} // namespace ne_vision
