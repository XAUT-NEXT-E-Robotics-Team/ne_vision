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

#include "ne_vision/models/ne_sion_model.hpp"
#include "ne_vision/utils/ne_debug.hpp"
#include "ne_vision/utils/ne_log.hpp"
#include "ne_vision/utils/ne_math.hpp"
#include "ne_vision/utils/ne_param.hpp"

#include "ne_vision/ballistic_compensation/ballistic_slove.hpp"

#include "ne_vision/ne_channals.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <vector>

namespace ne_vision
{
namespace sion
{

/* === AIM PREDICTOR 用来后续规划器预测 === */

bool NeSionAimPredictor::Init()
{
  if (is_init_predicted_)
    return true;

  const auto cap_stamp = GetCapStamp();

  // 使用NV_CHANNELS直接获取所需的IMU历史数据
  auto imu_history = NV_CHANNELS.imu_data_sPtr()->GetDataSince(
      cap_stamp,
      [](const interfaces::NeImuData_t& imu) { return imu.receive_stamp; });

  if (imu_history.empty())
  {
    // 没有更新的 IMU 时保留拍摄时刻的状态，不进行历史积分。
    // 后续规划仍需要姿态和角速度，优先沿用通道内最新的 IMU。
    interfaces::NeImuData_t imu_data;
    if (!NV_CHANNELS.imu_data_sPtr()->Receive(imu_data))
    {
      NV_WARN("Aim predictor has no IMU data; initialization failed");
      return false;
    }
    else
    {
      NV_WARN("Aim predictor has no IMU frames since cap_stamp; using current "
              "state and latest available IMU");
    }
    // 状态仍位于 cap_stamp，避免后续重复预测旧 IMU 到拍摄时刻的时间。
    imu_data.receive_stamp = cap_stamp;
    UpdateNewestImuData(imu_data);
    is_init_predicted_ = true;
    return true;
  }

  auto current_stamp = cap_stamp;

  // 使用所有的有效IMU历史帧进行高频全量积分，剥离滞后的延迟
  for (const auto& imu : imu_history)
  {
    if (imu.receive_stamp <= current_stamp)
      continue;

    double dt_step =
        std::chrono::duration<double>(imu.receive_stamp - current_stamp)
            .count();
    if (dt_step <= 0.0)
      continue;

    // === [AI实现] 开始 ===
    // 当前不使用自车加速度；串口透传的原始 IMU 比力含重力且在机体系，显式置零防止污染积分。
    const Eigen::Vector2d a_step = Eigen::Vector2d::Zero();
    // === [AI实现] 结束 ===

    NeSionState_t x_pred_step;
    NeSionModel::predictState(dt_step, state_, a_step, x_pred_step);
    state_ = x_pred_step;

    current_stamp = imu.receive_stamp;
  }

  is_init_predicted_ = true;

  auto imu_data = imu_history.back();
  imu_data.receive_stamp = current_stamp; // 更新为最新的IMU时间戳

  UpdateNewestImuData(imu_data); // 更新最新IMU数据
  return true;
}

void NeSionAimPredictor::Predict(double                         dt,
                                 const interfaces::NeImuData_t& imu_data,
                                 Eigen::Vector3d&               target_position,
                                 double&                        target_yaw,
                                 Eigen::Vector3d& target_velocity) const
{
  // 选板和预测
  NV_ASSERT(is_init_predicted_ &&
            "Aim predictor must be initialized before prediction!");

  // 1. 预测一段时间
  NeSionState_t x_pred;
  // === [AI实现] 开始 ===
  // 当前不使用加速度输入，显式置零避免原始 IMU 比力污染预测。
  const Eigen::Vector2d a = Eigen::Vector2d::Zero();
  // === [AI实现] 结束 ===

  NeSionModel::predictState(dt, state_, a, x_pred);

  // 原按云台朝向选板的逻辑，暂时保留供对照。
  // // 2. 获取当前云台YAW朝向
  // double gimbal_yaw = math::QuaternionToYaw(imu_data.quat);
  //
  // // 3. 计算四个装甲板位置，并取与云台朝向最小的那个
  // double min_yaw_diff = std::numeric_limits<double>::max();
  // for (int i = 0; i < 4; ++i)
  // {
  //   Eigen::Vector4d armor_pos;
  //   Eigen::Vector3d armor_vel;
  //   NeSionModel::h(i, x_pred, armor_pos, armor_vel);
  //   double armor_yaw = armor_pos(3);
  //   double yaw_diff = std::abs(math::WrapToPi(armor_yaw - gimbal_yaw +
  //   M_PI)); if (yaw_diff < min_yaw_diff)
  //   {
  //     min_yaw_diff = yaw_diff;
  //     target_position = armor_pos.head<3>();
  //     target_yaw = atan2(target_position.y(), target_position.x());
  //     target_velocity = armor_vel;
  //   }
  // }

  // 2. 使用预测时刻车中心指向小 YAW 原点的方向，不依赖当前云台朝向。
  const Eigen::Vector3d center_in_small = ToSmallYawOrigin(
      imu_data, Eigen::Vector3d(x_pred.p.x(), x_pred.p.y(), 0.0));
  const double center_to_origin_yaw =
      std::atan2(-center_in_small.y(), -center_in_small.x());

  // 3. 选择外法线与车中心指向原点方向夹角最小的装甲板。
  double min_yaw_diff = std::numeric_limits<double>::max();
  for (int i = 0; i < 4; ++i)
  {
    Eigen::Vector4d armor_pos;
    Eigen::Vector3d armor_vel;
    NeSionModel::h(i, x_pred, armor_pos, armor_vel);
    double armor_yaw = armor_pos(3);
    double yaw_diff =
        std::abs(math::WrapToPi(armor_yaw - center_to_origin_yaw));
    if (yaw_diff < min_yaw_diff)
    {
      min_yaw_diff = yaw_diff;
      target_position = ToSmallYawOrigin(imu_data, armor_pos.head<3>());
      target_yaw = atan2(target_position.y(), target_position.x());
      target_velocity = armor_vel;
    }
  }
}

NeSionModel::NeSionModel(const interfaces::NeArmors3D_t& init_armors)
{
  // 1. 参数赋值
  params_.LoadParam();

  // 2. 首次初始化
  initializeModel(init_armors, models_);
}

// === [AI实现] 开始 ===
// [AI实现] 冷启动期间三个假设独立传播，确认后才进行模式交互。
void NeSionModel::Predict(const interfaces::NeImuData_t& imu_data, double dt)
{
  if (!initialized_ || !std::isfinite(dt) || dt <= 0)
    return;
  if (phase_ == FilterPhase::IMM_TRACKING)
    mix(dt);
  // === [AI实现] 开始 ===
  // 当前不使用加速度输入，显式置零避免原始 IMU 比力污染预测。
  const AccDate_t zero_acc = AccDate_t::Zero();
  for (auto& model : models_)
    predictAndUpdateOnce(imu_data, dt, zero_acc, model);
  // === [AI实现] 结束 ===
  fused_state_ = meanState(mode_probs_);
}

// [AI实现] 无惯性输入的离线预测。
void NeSionModel::Predict(double dt)
{
  interfaces::NeImuData_t imu{};
  imu.acc.setZero();
  Predict(imu, dt);
}

// [AI实现] 以第一个名义状态为参考求欧氏均值，偏航单独取圆均值。
NeSionState_t NeSionModel::meanState(const Weights& weights) const
{
  const auto& ref = models_[0].esikf_data.x;
  ErrorState_t dx = ErrorState_t::Zero();
  double sine = 0, cosine = 0;
  for (size_t i = 0; i < models_.size(); ++i)
  {
    const auto& x = models_[i].esikf_data.x;
    dx += weights[i] * (x - ref);
    sine += weights[i] * std::sin(x.yaw);
    cosine += weights[i] * std::cos(x.yaw);
  }
  auto result = ref + dx;
  result.yaw = std::atan2(sine, cosine);
  return result;
}

// [AI实现] 所有条件均值、协方差必须从同一份上帧后验计算。
void NeSionModel::mix(double dt)
{
  const double stay = std::clamp(std::exp(-dt / 0.2), 0.7, 0.99);
  Weights prediction{};
  std::array<NeSionState_t, 3> states;
  std::array<ErrorStateMat_t, 3> covs;
  for (size_t j = 0; j < models_.size(); ++j)
  {
    Weights weights{};
    for (size_t i = 0; i < models_.size(); ++i)
    {
      weights[i] = mode_probs_[i] * (i == j ? stay : (1 - stay) / 2);
      prediction[j] += weights[i];
    }
    for (double& w : weights)
      w /= prediction[j];
    states[j] = meanState(weights);
    covs[j].setZero();
    for (size_t i = 0; i < models_.size(); ++i)
    {
      const auto& data = models_[i].esikf_data;
      const auto dx = data.x - states[j];
      covs[j] += weights[i] * (data.eP + dx * dx.transpose());
    }
  }
  for (size_t j = 0; j < models_.size(); ++j)
  {
    auto& data = models_[j].esikf_data;
    data.x = states[j];
    data.eP = 0.5 * (covs[j] + covs[j].transpose());
  }
  mode_probs_ = prediction;
}

// [AI实现] 三个模式共用静态方差，每帧只更新一次。
void NeSionModel::updateStaticVariance(const Armor& armor)
{
  const double z = armor.static_z_var > 0 ? armor.static_z_var : armor.cov(2, 2);
  const double rad = armor.static_rad_var > 0
                         ? armor.static_rad_var : armor.RadialVariance(armor.cov);
  if (std::isfinite(z) && z > 0)
    ema_static_z_var_ += 0.1 * (std::clamp(z, 1e-6, 1e-2) - ema_static_z_var_);
  if (std::isfinite(rad) && rad > 0)
    ema_static_rad_var_ += 0.1 * (std::clamp(rad, 1e-7, 0.25) - ema_static_rad_var_);
}

// [AI实现] 仅在存在共同匹配时比较名义似然，避免缺测模式获得虚假优势。
void NeSionModel::updateProbabilities()
{
  // 全部硬拒绝时保留预测概率，避免异常帧仅通过概率重分配改变融合状态。
  if (std::all_of(models_.begin(), models_.end(),
                  [](const auto& m) { return m.matched; }) &&
      std::any_of(models_.begin(), models_.end(),
                  [](const auto& m) { return m.divergence_count == 0; }))
  {
    for (size_t i = 0; i < models_.size(); ++i)
      mode_probs_[i] = std::log(mode_probs_[i]) + models_[i].log_likelihood;
    const double peak = *std::max_element(mode_probs_.begin(), mode_probs_.end());
    double sum = 0;
    for (double& w : mode_probs_)
    {
      w = std::exp(w - peak);
      sum += w;
    }
    for (double& w : mode_probs_)
      w /= sum;
  }
  double total = 0;
  for (double& w : mode_probs_)
  {
    w = std::max(w, 0.01);
    total += w;
  }
  for (double& w : mode_probs_)
    w /= total;
}

// [AI实现] 冷启动只比较有有效观测、未发散的假设。
void NeSionModel::selectHypothesis()
{
  size_t best = models_.size();
  bool ready = false;
  for (size_t i = 0; i < models_.size(); ++i)
  {
    const auto& m = models_[i];
    if (!m.update_count || m.is_diverged || m.divergence_count)
      continue;
    ready |= m.update_count >= static_cast<size_t>(params_.init_max_count_value);
    if (best == models_.size() || m.cumulative_cost < models_[best].cumulative_cost)
      best = i;
  }
  if (best == models_.size())
    return;
  mode_probs_ = {};
  mode_probs_[best] = 1;
  if (!ready)
    return;

  const auto winner = models_[best];
  for (size_t j = 0; j < models_.size(); ++j)
  {
    auto& m = models_[j];
    m = winner;
    m.current_var_a = params_.mode_a[j];
    m.current_var_beta = params_.mode_beta[j];
    m.is_diverged = false;
    m.divergence_count = 0;
  }
  phase_ = FilterPhase::IMM_TRACKING;
  mode_probs_ = {0.5, 0.25, 0.25};
}

// [AI实现] 非有限结果及越界状态不能进入下一次混合。
bool NeSionModel::outsideBounds(const NeSionState_t& x) const
{
  return !(x - NeSionState_t{}).allFinite() ||
         std::abs(x.omega) >= params_.max_omega ||
         x.R1 < params_.min_R || x.R1 > params_.max_R ||
         x.R2 < params_.min_R || x.R2 > params_.max_R;
}

// [AI实现] 未观测到标记时只保留预测，无须累计拒绝次数。
void NeSionModel::Update(const interfaces::NeArmors3D_t& armors)
{
  motion_cov_std_ = 0;
  if (armors.armors.empty())
    return;
  if (!initialized_)
  {
    initializeModel(armors, models_);
    return;
  }
  const auto& armor = *std::min_element(
      armors.armors.begin(), armors.armors.end(), [](const auto& a, const auto& b) {
        return a.t.squaredNorm() < b.t.squaredNorm();
      });
  motion_cov_std_ = armor.motion_cov_std;
  updateStaticVariance(armor);
  const bool tracking = phase_ == FilterPhase::IMM_TRACKING;
  const bool lock = !tracking || std::abs(fused_state_.omega) < params_.omega_dead_band;
  for (auto& m : models_)
  {
    m.matched = false;
    if (!m.is_diverged)
      updateOnce(armor, m, lock);
    m.is_diverged = outsideBounds(m.esikf_data.x) || !m.esikf_data.eP.allFinite() ||
                    m.divergence_count >= params_.max_divergence_count;
  }
  const auto failed = [](const auto& m) { return m.is_diverged; };
  if ((tracking && std::any_of(models_.begin(), models_.end(), failed)) ||
      std::all_of(models_.begin(), models_.end(), failed))
  {
    initializeModel(armors, models_);
    return;
  }
  if (tracking)
    updateProbabilities();
  else
    selectHypothesis();
  fused_state_ = meanState(mode_probs_);
  last_nis_ = 0;
  for (size_t i = 0; i < models_.size(); ++i)
    last_nis_ += mode_probs_[i] * models_[i].last_nis;
}
// === [AI实现] 结束 ===

/* === 统合函数区 === */

void NeSionModel::initializeModel(const interfaces::NeArmors3D_t& init_armors,
                                  Models_t&                       models)
{
  if (init_armors.armors.empty())
  {
    NV_WARN("No armors observed during model initialization!");
    return;
  }

  models = {}; // [AI实现] 清空上一次跟踪的计数和模式噪声
  // 由第0块装甲板反推车中心，提供输值
  const auto&  armor = init_armors.armors[0];
  const double init_yaw = math::WrapToPi(armor.yaw);
  auto&        x = models.at(0).esikf_data.x;
  x.p.x() = armor.t.x() - params_.init_R * std::cos(init_yaw);
  x.p.y() = armor.t.y() - params_.init_R * std::sin(init_yaw);
  x.yaw = init_yaw;
  x.v.setZero();
  x.R1 = x.R2 = params_.init_R;
  x.z1 = x.z2 = armor.t.z();

  // === [AI实现] 开始 ===
  phase_ = FilterPhase::INIT_MULTI_HYPOTHESIS;
  mode_probs_ = {1, 0, 0};
  ema_static_z_var_ = 1e-4;
  ema_static_rad_var_ = 2e-2;
  last_nis_ = 0;
  motion_cov_std_ = armor.motion_cov_std;
  updateStaticVariance(armor);
  initialized_ = true;
  // === [AI实现] 结束 ===

  // 设置初始噪声，按照噪声范围的最大值设置
  // 首帧只观测到一块装甲板，车中心还需计入初始半径的不确定性。
  const double r_sigma =
      std::clamp(0.5 * std::max(params_.max_R - params_.init_R,
                                params_.init_R - params_.min_R),
                 0.05,
                 0.10);
  const double r_var = r_sigma * r_sigma;
  const auto&  cov = armor.cov;
  auto&        eP = models.at(0).esikf_data.eP;
  eP.setZero();
  eP(P_X_IDX, P_X_IDX) =
      std::max(0.06 * 0.06, cov(MEASURE_X_IDX, MEASURE_X_IDX)) + r_var;
  eP(P_Y_IDX, P_Y_IDX) =
      std::max(0.06 * 0.06, cov(MEASURE_Y_IDX, MEASURE_Y_IDX)) + r_var;
  eP(DP_X_IDX, DP_X_IDX) = eP(DP_Y_IDX, DP_Y_IDX) = 2.5 * 2.5;
  eP(YAW_IDX, YAW_IDX) =
      std::max(0.15 * 0.15, cov(MEASURE_YAW_IDX, MEASURE_YAW_IDX));
  eP(OMEGA_IDX, OMEGA_IDX) = std::pow(std::max(5.0, params_.init_omega), 2);
  eP(Z1_IDX, Z1_IDX) = std::max(0.06 * 0.06, cov(MEASURE_Z_IDX, MEASURE_Z_IDX));
  eP(Z2_IDX, Z2_IDX) = 0.10 * 0.10;
  eP(R1_IDX, R1_IDX) = eP(R2_IDX, R2_IDX) = r_var;

  // 初始化评估信息
  models.at(0).cumulative_cost = 0;
  models.at(0).update_count = 0;

  models.at(1) = models.at(0);
  models.at(2) = models.at(0);

  models.at(0).esikf_data.x.omega = 0;
  models.at(1).esikf_data.x.omega = params_.init_omega;
  models.at(2).esikf_data.x.omega = -params_.init_omega;

  // === [AI实现] 开始 ===
  for (auto& m : models)
    m.esikf_data.x_pred = m.esikf_data.x;
  fused_state_ = x;
  // === [AI实现] 结束 ===
}

// 针对特定的status进行一次预测更新
void NeSionModel::predictAndUpdateOnce(const interfaces::NeImuData_t& imu_data,
                                       const double                   dt,
                                       const AccDate_t&               a,
                                       ModelStatus_t&                 model)
{
  auto& x = model.esikf_data.x;
  auto& x_pred = model.esikf_data.x_pred;
  auto& eP = model.esikf_data.eP;

  // 1. 进行状态预测
  predictState(dt, x, a, x_pred);

  // 2. 更新误差状态预测协方差
  ErrorStateMat_t Q, F;
  computeQ(dt, model.current_var_a, model.current_var_beta, Q);
  computeF(dt, F);
  eP = F * eP * F.transpose() + Q;

  // 同步提交预测，后续无有效观测时仍保留本帧状态。
  x = x_pred;
}

// === [AI实现] 开始 ===
// [AI实现] 匹配和模式似然始终使用原始观测噪声，只有更新增益与 Joseph 项降权。
void NeSionModel::updateOnce(const Armor& armor, ModelStatus_t& model,
                             bool lock_radius)
{
  auto& x = model.esikf_data.x;
  auto& x_pred = model.esikf_data.x_pred;
  auto& eP = model.esikf_data.eP;
  x_pred = x;
  Measurement_t z;
  z << armor.t, math::WrapToPi(armor.yaw);
  NePeriodicNumber_t matched_id;
  double cost, nis;
  if (!matchID(armor, z, x_pred, eP, matched_id, cost, nis))
    return;

  model.matched = true;
  model.last_nis = nis;
  model.log_likelihood = -0.5 * cost;
  if (nis >= 45.)
  {
    ++model.divergence_count;
    return;
  }
  model.divergence_count = 0;
  const MeasurementNoiseCov_t R = std::max(1., nis / 9.5) * armor.cov;
  if (phase_ == FilterPhase::INIT_MULTI_HYPOTHESIS)
  {
    model.cumulative_cost = model.update_count == 0 ? cost :
        params_.init_alpha * model.cumulative_cost + (1 - params_.init_alpha) * cost;
    ++model.update_count;
  }

  // 迭代更新
  HJac_t H;
  K_t    K;
  auto   x_pred_start = x_pred; // 最初的先验
  for (size_t iter = 0; iter < params_.max_iter; ++iter)
  {
    // 1 计算测量预测值
    Measurement_t z_pred;
    h(matched_id, x_pred, z_pred);

    // 2 计算测量残差
    Measurement_t r = z - z_pred;
    r(MEASURE_YAW_IDX) = math::WrapToPi(r(MEASURE_YAW_IDX));

    // 3 计算测量雅克比
    computeH(matched_id, x_pred, H);

    // 低角速度死区处理
    if (lock_radius)
    {
      H.col(R1_IDX).setZero();
      H.col(R2_IDX).setZero();
    }

    // 4. 计算卡尔曼增益
    const K_t                   PHt = eP * H.transpose();
    const MeasurementNoiseCov_t S = H * PHt + R;
    K = S.ldlt().solve(PHt.transpose()).transpose();
    if (lock_radius)
    {
      // 重新锁定时仍可能有交叉协方差，不直接用K更新半径。
      K.row(R1_IDX).setZero();
      K.row(R2_IDX).setZero();
    }

    // 5. 更新名义状态
    ErrorState_t ex = K * r - (ErrorStateMat_t::Identity() - K * H) *
                                  (x_pred - x_pred_start);
    if (lock_radius)
    {
      ex(R1_IDX) = 0;
      ex(R2_IDX) = 0;
    }
    x_pred += ex; // 更新名义状态

    if (ex.norm() < params_.epsilon)
    {
      // 如果更新量足够小就认为收敛了，提前退出迭代
      break;
    }
  }

  // 6. 使用最后一次迭代的增益做 Joseph 更新，消除舍入引入的不对称。
  //    Joseph 形式比标准简化 KF 更新形式更稳定，且具有一些数学优势。
  x = x_pred;
  const ErrorStateMat_t I_KH = ErrorStateMat_t::Identity() - K * H;
  eP = I_KH * eP * I_KH.transpose() + K * R * K.transpose();
  eP = (0.5 * (eP + eP.transpose())).eval();
}
// === [AI实现] 结束 ===

/* === 工具函数区 === */

// 名义状态预测函数
void NeSionModel::predictState(const double        dt,
                               const NeSionState_t x,
                               const AccDate_t&    a,
                               NeSionState_t&      x_pred)
{
  // 位置预测：p' = p + v*dt + 0.5*a*dt^2
  x_pred.p = x.p + x.v * dt + 0.5 * a * dt * dt;

  // 速度预测：v' = v + a*dt
  x_pred.v = x.v + a * dt;

  // yaw预测：yaw' = yaw + omega*dt
  x_pred.yaw = x.yaw + x.omega * dt;
  x_pred.yaw = math::WrapToPi(x_pred.yaw); // 保持在[-pi, pi]

  // omega预测：omega' = omega + beta*dt
  x_pred.omega = x.omega;

  // z1和z2保持不变
  x_pred.z1 = x.z1;
  x_pred.z2 = x.z2;

  // R1和R2保持不变
  x_pred.R1 = x.R1;
  x_pred.R2 = x.R2;
}

// 计算过程噪声协方差矩阵Q
void NeSionModel::computeQ(double           dt,
                           double           var_a,
                           double           var_beta,
                           ErrorStateMat_t& Q)
{
  Q.setZero();
  if (dt <= 0.0)
    return;

  // 连续白噪声加速度模型 (CWNA)。var_a 和 var_beta 为连续噪声谱密度。
  // 对每组位置和速度，积分得到 q * [[dt³/3, dt²/2], [dt²/2, dt]]。
  const double dt2 = dt * dt;
  const double dt3 = dt2 * dt;

  // 1. 平移
  Q.block<2, 2>(P_X_IDX, P_X_IDX) =
      var_a * dt3 / 3.0 * Eigen::Matrix2d::Identity();
  Q.block<2, 2>(P_X_IDX, DP_X_IDX) =
      0.5 * var_a * dt2 * Eigen::Matrix2d::Identity();
  Q.block<2, 2>(DP_X_IDX, P_X_IDX) = Q.block<2, 2>(P_X_IDX, DP_X_IDX);
  Q.block<2, 2>(DP_X_IDX, DP_X_IDX) = var_a * dt * Eigen::Matrix2d::Identity();

  // 2. 旋转
  Q(YAW_IDX, YAW_IDX) = var_beta * dt3 / 3.0;
  Q(YAW_IDX, OMEGA_IDX) = Q(OMEGA_IDX, YAW_IDX) = 0.5 * var_beta * dt2;
  Q(OMEGA_IDX, OMEGA_IDX) = var_beta * dt;

  // === [AI实现] 开始 ===
  // 标量随机游走稳态增益 K 对应的单步过程方差，已包含 dt。
  auto step = [dt](double tau, double variance) {
    const double k = std::clamp(1. - std::exp(-dt / tau), 1e-6, 0.99);
    return k * k / (1. - k) * variance;
  };
  Q(Z1_IDX, Z1_IDX) = Q(Z2_IDX, Z2_IDX) = step(params_.tau_z, ema_static_z_var_);
  Q(R1_IDX, R1_IDX) = Q(R2_IDX, R2_IDX) = step(params_.tau_R, ema_static_rad_var_);
  // === [AI实现] 结束 ===
}

// 计算预测雅克比
void NeSionModel::computeF(double dt, ErrorStateMat_t& F)
{
  F = ErrorStateMat_t::Identity();
  F(0, 2) = dt; // 位置 p_x 对 速度 v_x 的偏导
  F(1, 3) = dt; // 位置 p_y 对 速度 v_y 的偏导
  F(4, 5) = dt; // 角度 yaw 对 角速度 omega 的偏导
}

// 观测函数h
void NeSionModel::h(const NePeriodicNumber_t id,
                    const NeSionState_t&     x,
                    Measurement_t&           z)
{
  Eigen::Vector3d d_v; // dummy velocity
  h(id, x, z, d_v);
}

void NeSionModel::h(const NePeriodicNumber_t id,
                    const NeSionState_t&     x,
                    Measurement_t&           z,
                    Eigen::Vector3d&         v)
{
  // 1. 根据id获取对应的装甲板参数
  const double x_z = (id % 2 == 0) ? x.z1 : x.z2; // 根据id选择z1或z2
  const double x_R = (id % 2 == 0) ? x.R1 : x.R2; // 根据id选择R1或R2

  // 该ID的对应装甲板是机体x轴逆时针转过多少度（相对于机体坐标系）
  const double offset_yaw = -id * M_PI / 2.0;

  // 2. 根据状态计算观测值
  z(MEASURE_X_IDX) = x.p.x() + x_R * std::cos(x.yaw + offset_yaw);
  z(MEASURE_Y_IDX) = x.p.y() + x_R * std::sin(x.yaw + offset_yaw);
  z(MEASURE_Z_IDX) = x_z;
  z(MEASURE_YAW_IDX) = x.yaw + offset_yaw;

  // 3. 计算目标速度（运动学模型）
  v.x() = x.v.x() - x_R * std::sin(x.yaw + offset_yaw) * x.omega;
  v.y() = x.v.y() + x_R * std::cos(x.yaw + offset_yaw) * x.omega;
  v.z() = 0; // 模型无Z轴速度估计
}

void NeSionModel::computeH(const NePeriodicNumber_t id,
                           const NeSionState_t&     x,
                           HJac_t&                  H)
{
  H = HJac_t::Zero();

  // 1. 根据不同装甲板编号提取对应的参数和索引
  double yaw_offset = -id * M_PI / 2.0;        // 根据ID计算yaw偏移
  int r_idx = (id % 2 == 0) ? R1_IDX : R2_IDX; // 根据ID选择R1或R2的索引
  int z_idx = (id % 2 == 0) ? Z1_IDX : Z2_IDX; // 根据ID选择z1或z2的索引
  double R = (id % 2 == 0) ? x.R1 : x.R2;      // 根据ID选择R1或R2的值

  // 2. 提前计算三角函数
  double theta_total = x.yaw + yaw_offset;
  double sin_theta = std::sin(theta_total);
  double cos_theta = std::cos(theta_total);

  // 3. 填充非零偏导数
  // 对 p_x, p_y 的偏导
  H(0, 0) = 1.0;
  H(1, 1) = 1.0;

  // 对 yaw 的偏导
  H(0, 4) = -R * sin_theta;
  H(1, 4) = R * cos_theta;
  H(3, 4) = 1.0;

  // 对 z (z1或z2) 的偏导
  H(2, z_idx) = 1.0;

  // 对 R (R1或R2) 的偏导
  H(0, r_idx) = cos_theta;
  H(1, r_idx) = sin_theta;
}

// 马氏距离ID匹配
// 可能会出现匹配失败。我们可以合理的设置阈值来判断是否为合理的匹配
// 宁可错杀一千，也不放过一个，不要让错误的匹配污染观测器
bool NeSionModel::matchID(const interfaces::NeArmors3D_t::Armor3D_t& armor,
                          const Measurement_t&                       z,
                          const NeSionState_t&                       x_pred,
                          const ErrorStateMat_t&                     eP,
                          NePeriodicNumber_t&                        matched_id,
                          double&                                    cost,
                          double&                                    nis)
{
  // 来自julyfun的思路，让我们把整车模型展开来看，看看这个装甲板花落谁家

  // 打包观测协方差为矩阵
  auto& R = armor.cov;

  // 计算马氏距离
  auto compute_mahalanobis_distance = [&](const NePeriodicNumber_t id,
                                          double& tmp_cost) -> double {
    // 1. 获取从预测值得到的观测值
    Measurement_t z_pred;
    h(id, x_pred, z_pred);

    // 2. 计算残差
    Eigen::Vector4d residual = z - z_pred;
    residual(MEASURE_YAW_IDX) = math::WrapToPi(residual(MEASURE_YAW_IDX));

    // 3. 获取新息协方差S
    HJac_t H;
    computeH(id, x_pred, H);
    Eigen::Matrix4d S = H * eP * H.transpose() + R;

    // === [AI实现] 开始 ===
    // 同一次分解计算 NIS 和对数行列式，跳过非正定的新息协方差。
    const Eigen::LLT<Eigen::Matrix4d> llt(S);
    if (llt.info() != Eigen::Success)
      return std::numeric_limits<double>::infinity();
    const double nis_value = residual.dot(llt.solve(residual));
    tmp_cost = nis_value + 2 * llt.matrixLLT().diagonal().array().log().sum();
    return std::isfinite(tmp_cost) ? nis_value : std::numeric_limits<double>::infinity();
    // === [AI实现] 结束 ===
  };

  double min_mahalanobis_distance = std::numeric_limits<double>::max();
  double best_cost = std::numeric_limits<double>::max();
  int    best_id = -1;
  for (int id = 0; id < 4; ++id)
  {
    // 限制范围，如果yaw差值过大，就不考虑这个ID了，直接跳过
    Measurement_t z_pred;
    h(id, x_pred, z_pred);
    double yaw_diff =
        math::WrapToPi(z_pred(MEASURE_YAW_IDX) - z(MEASURE_YAW_IDX));
    if (std::abs(yaw_diff) > M_PI / 2.0)
      continue;

    double distance = compute_mahalanobis_distance(id, cost);
    if (distance < min_mahalanobis_distance)
    {
      min_mahalanobis_distance = distance;
      best_cost = cost;
      best_id = id;
    }
  }

  if (best_id == -1)
  {
    return false;
  }

  cost = best_cost;
  matched_id = best_id;
  nis = min_mahalanobis_distance;
  // NV_INFO("Matched armor ID={}, Mahalanobis distance squared={}", matched_id,
  //         nis);

  return true;
}

} // namespace sion
} // namespace ne_vision
