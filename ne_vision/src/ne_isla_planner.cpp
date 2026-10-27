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

#include <stdexcept>
#include <cmath>
#include <limits>

#include "ne_vision/planner/ne_isla_planner.hpp"
#include "ne_vision/utils/ne_debug.hpp"

namespace ne_vision
{

Eigen::VectorXd NeIslaPlanner::computeFrawCol(const Eigen::VectorXd& u)
{
  // 单轴 u = [p0, v0, q1, ..., qN, vN]^T。
  // waypoint_num = N + 1，u.size() = N + 3 = waypoint_num + 2。
  const Eigen::Index waypoint_num = config_.waypoint_num;
  NV_ASSERT(u.size() == waypoint_num + 2 && u.allFinite() &&
            "invalid spline parameter vector");

  // 两轴共享 F_raw，计算其一列时只需单轴基响应。
  using ScalarMINCO = SplineTrajectory::CubicSplineND<1>;

  // 从u中提取路点
  ScalarMINCO::CoefficientMatrix points(waypoint_num, 1);
  points(0, 0) = u(0); // p0
  points.bottomRows(waypoint_num - 1) =
      u.segment(2, waypoint_num - 1); // q1 ... qN

  // 从u中提取边界速度
  SplineTrajectory::BoundaryConditions<1> boundary;
  boundary.start_velocity(0) = u(1);              // v0
  boundary.end_velocity(0) = u(waypoint_num + 1); // vN

  ScalarMINCO s(durations_, points, 0.0, boundary);
  if (!s.isValid())
    throw std::runtime_error("invalid spline basis response");

  // 根据采样时间戳向量采样
  Eigen::VectorXd f_raw_col(sample_stamps_.size() * 2);
  for (unsigned int i = 0; i < sample_stamps_.size(); ++i)
  {
    auto v = s.polynomial().evaluateDerivatives<2>(sample_stamps_[i]);
    f_raw_col[i * 2] = v[0][0];     // 位置
    f_raw_col[i * 2 + 1] = v[2][0]; // 加速度
  }

  return f_raw_col;
}

NeIslaPlanner::NeIslaPlanner(const NeIslaPlannerConfig_t& config)
    : config_(config)
{
  NV_ASSERT(config_.waypoint_num >= 2 && std::isfinite(config_.waypoint_T) &&
            config_.waypoint_T > 0.0 && "invalid spline time grid");
  for (double weight :
       {config_.w_p_yaw, config_.w_a_yaw, config_.w_p_pitch, config_.w_a_pitch})
    NV_ASSERT(std::isfinite(weight) && weight > 0.0 &&
              "spline weights must be finite and positive");
  const std::size_t intervals =
      static_cast<std::size_t>(config_.sample_num) + 1;
  NV_ASSERT(intervals <= (std::numeric_limits<unsigned int>::max() - 1) /
                             (config_.waypoint_num - 1) &&
            "too many spline samples");

  // 1. 初始化相关时间数组
  durations_.resize(config_.waypoint_num - 1, config_.waypoint_T);

  // 计算采样时间戳数组
  sample_stamps_.resize(config_.GetSampleNumSum());
  sample_stamps_[0] = 0.0;
  const double sample_duration = config_.waypoint_T / (1 + config_.sample_num);
  for (unsigned int i = 1; i < config_.GetSampleNumSum(); ++i)
    sample_stamps_[i] = i * sample_duration;

  // 2. 推导初始化关系矩阵F_raw
  // 输入向量仅一项为1，其余均为0
  Eigen::VectorXd u(config_.waypoint_num + 2);
  Eigen::MatrixXd F_raw(sample_stamps_.size() * 2, u.size());
  for (int i = 0; i < u.size(); ++i)
  {
    u.setZero();
    u(i) = 1.0;
    auto F_raw_col = computeFrawCol(u);
    F_raw.col(i) = F_raw_col;
  }

  // 3. 两轴共享原始映射，分别对位置行、加速度行乘平方根权重。
  auto weight_axis =
      [&](Eigen::MatrixXd& A, Eigen::MatrixXd& B, double w_p, double w_a) {
        Eigen::VectorXd sqrt_weights(F_raw.rows());
        for (Eigen::Index j = 0; j < F_raw.rows() / 2; ++j)
        {
          // 填写权重
          // 偶数：位置根号权重 奇数：加速度根号权重
          sqrt_weights(2 * j) = std::sqrt(w_p * sample_duration);
          sqrt_weights(2 * j + 1) = std::sqrt(w_a * sample_duration);
        }
        B = sqrt_weights.asDiagonal() * F_raw.leftCols(2);
        A = sqrt_weights.asDiagonal() * F_raw.rightCols(u.size() - 2);
        NV_ASSERT(A.allFinite() && B.allFinite() && "invalid weighted F_raw");
      };

  Eigen::MatrixXd yaw_A, pitch_A;

  weight_axis(yaw_A, yaw_B_, config_.w_p_yaw, config_.w_a_yaw);
  weight_axis(pitch_A, pitch_B_, config_.w_p_pitch, config_.w_a_pitch);

  // 4. 预计算A矩阵的薄QR结果
  qr_yaw_.compute(yaw_A);
  qr_pitch_.compute(pitch_A);
  NV_ASSERT(qr_yaw_.rank() == yaw_A.cols() &&
            qr_pitch_.rank() == pitch_A.cols() && "invalid spline A matrix");
}

NeIslaPlanner::~NeIslaPlanner() = default;

bool NeIslaPlanner::Plan(const NeIslaPlannerRefTrajFunc& ref_traj_func,
                         const double                    this_last_delta,
                         const Eigen::Vector4d&          default_state,
                         NeIslaPlannerTraj_t&            res_traj)
{
  NV_ASSERT(default_state.allFinite() && "invalid default planner state");

  // 1. 构建初值向量
  Eigen::Vector2d x0_yaw;
  Eigen::Vector2d x0_pitch;
  if (is_last_s_valid_ && config_.last_traj_valid_delta >= this_last_delta)
  {
    // 上次样条仍然有效，使用上次样条的末端状态作为初值
    NV_ASSERT(last_s_sptr_ && last_s_sptr_->isValid() &&
              "last spline is invalid");
    auto v = last_s_sptr_->polynomial().evaluateDerivatives<2>(this_last_delta);
    x0_yaw[0] = v[0][0];   // 位置
    x0_yaw[1] = v[1][0];   // 速度
    x0_pitch[0] = v[0][1]; // 位置
    x0_pitch[1] = v[1][1]; // 速度
  }
  else
  {
    // 上次样条无效，使用默认值作为初值
    x0_yaw = default_state.head<2>();   // [yaw, yaw速度]
    x0_pitch = default_state.tail<2>(); // [pitch, pitch速度]
  }

  // 2. 参考轨迹采样
  // 加速度一律设为0，位置按照参考设置
  // yaw 从实际初值开始逐点展开；相邻采样点的真实角差应小于 pi。
  // pitch 不作展开，避免改变云台俯仰角的物理含义。
  Eigen::VectorXd ref_traj_yaw(sample_stamps_.size() * 2);
  Eigen::VectorXd ref_traj_pitch(sample_stamps_.size() * 2);
  // 参考与 A、B 使用相同的平方根权重，保证残差对应原始跟踪代价。
  const double sample_duration = config_.waypoint_T / (1 + config_.sample_num);
  const double sqrt_w_p_yaw = std::sqrt(config_.w_p_yaw * sample_duration);
  const double sqrt_w_p_pitch = std::sqrt(config_.w_p_pitch * sample_duration);
  double previous_yaw = x0_yaw[0];
  for (unsigned int i = 0; i < sample_stamps_.size(); ++i)
  {
    Eigen::Vector2d ref_point = ref_traj_func(sample_stamps_[i]);
    previous_yaw += math::WrapToPi(ref_point[0] - previous_yaw);
    ref_traj_yaw[i * 2] = sqrt_w_p_yaw * previous_yaw;     // 加权位置
    ref_traj_yaw[i * 2 + 1] = 0.0;                         // 加速度
    ref_traj_pitch[i * 2] = sqrt_w_p_pitch * ref_point[1]; // 加权位置
    ref_traj_pitch[i * 2 + 1] = 0.0;                       // 加速度
  }

  // 3. 求解最小二乘
  Eigen::VectorXd d_yaw = ref_traj_yaw - yaw_B_ * x0_yaw;
  Eigen::VectorXd d_pitch = ref_traj_pitch - pitch_B_ * x0_pitch;
  Eigen::MatrixXd z_yaw = qr_yaw_.solve(d_yaw);
  Eigen::MatrixXd z_pitch = qr_pitch_.solve(d_pitch);

  // 4. 构建当前样条并提交
  const Eigen::Index       segment_num = config_.waypoint_num - 1;
  MINCO::CoefficientMatrix points(config_.waypoint_num, 2);
  points.row(0) << x0_yaw[0], x0_pitch[0];
  // z 的前 N 项是未来节点位置，最后一项是末端速度。
  points.col(0).tail(segment_num) = z_yaw.col(0).head(segment_num);
  points.col(1).tail(segment_num) = z_pitch.col(0).head(segment_num);

  SplineTrajectory::BoundaryConditions<2> boundary;
  boundary.start_velocity << x0_yaw[1], x0_pitch[1];
  boundary.end_velocity << z_yaw(segment_num, 0), z_pitch(segment_num, 0);
  curr_s_sptr_ = std::make_shared<MINCO>(durations_, points, 0.0, boundary);
  if (!curr_s_sptr_->isValid())
    return false;

  // 5. 输出样条
  res_traj.s = *curr_s_sptr_;
  res_traj.max_time_s = curr_s_sptr_->duration();

  // 6. 更新上次样条：无论是否有效，保存当前样条作为上次样条
  last_s_sptr_ = std::move(curr_s_sptr_);
  is_last_s_valid_ = true;
  return true;
}
} // namespace ne_vision
