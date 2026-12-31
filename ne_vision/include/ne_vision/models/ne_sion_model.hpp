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
// ABAB 你不可能通过名字知道这是什么模型 ABAB
//
// 感谢 Sion 和 Erica 保佑模型正常
//
// 反小陀螺整车模型，文档见DOCS
//
// 注意：请不要直接为该模型创建任务，其实你也创建不了。
//      请将其放在tracker 3d运行，哪里可能还有更多模型再运行。
//
// Tip: 由SO2特殊的交换性质，因此广义加法等同于相加并重映射到PI
//
// 一些名称和符号说明
// state 或 x： 名义状态
// error_state 或 ex： 误差状态

#pragma once

// === [AI实现] 开始 ===
#include <algorithm>
#include <cmath>
// === [AI实现] 结束 ===
#include <array>
#include <chrono>

#include "Eigen/Dense"
#include "ne_vision/interfaces/ne_armors_3d.hpp"
#include "ne_vision/interfaces/ne_imu_data.hpp"
#include "ne_vision/interfaces/types/ne_aim_predictor.hpp"
#include "ne_vision/utils/ne_math.hpp"
#include "ne_vision/utils/ne_log.hpp"
#include "ne_vision/utils/ne_param.hpp"

namespace ne_vision
{

namespace sion
{

// 定义一些常量
// constexpr 好处是含有命名空间
constexpr size_t STATE_DIM =
    10; // 状态维度：位置(3) + 速度(3) + yaw(1) + omega(1) + z1(1) + z2(1)
constexpr size_t P_X_IDX = 0;   // 位置x
constexpr size_t P_Y_IDX = 1;   // 位置y
constexpr size_t DP_X_IDX = 2;  // 速度x
constexpr size_t DP_Y_IDX = 3;  // 速度y
constexpr size_t YAW_IDX = 4;   // yaw角
constexpr size_t OMEGA_IDX = 5; // yaw角速度
constexpr size_t Z1_IDX = 6;    // 装甲板1高度
constexpr size_t Z2_IDX = 7;    // 装甲板2高度
constexpr size_t R1_IDX = 8;    // 装甲板1半径
constexpr size_t R2_IDX = 9;    // 装甲板2半径

constexpr size_t MEASURE_X_IDX = 0;   // 测量位置x
constexpr size_t MEASURE_Y_IDX = 1;   // 测量位置y
constexpr size_t MEASURE_Z_IDX = 2;   // 测量位置z
constexpr size_t MEASURE_YAW_IDX = 3; // 测量装甲板yaw

// 名义状态结构体
struct NeSionState_t
{
  using Vector10d_t = Eigen::Matrix<double, STATE_DIM, 1>;

  Eigen::Vector2d p;      // 位置
  Eigen::Vector2d v;      // 速度
  double          yaw;    // 整车yaw角
  double          omega;  // 整车yaw角速度
  double          z1, z2; // 两组装甲板高度
  double          R1, R2; // 两组装甲板半径

  // 构造函数和初始化
  NeSionState_t()
      : p(Eigen::Vector2d::Zero()), v(Eigen::Vector2d::Zero()), yaw(0),
        omega(0), z1(0), z2(0), R1(0.3), R2(0.3)
  {
    // 注意：初始半径不要给0
  }

  // 广义加法重载
  // 输入为误差状态或等同的小量
  NeSionState_t operator+(const Vector10d_t ex) const
  {
    // 只有YAW的操作有所区别，其他都是普通的加法
    NeSionState_t res;
    res.p = p + ex.segment<2>(P_X_IDX);
    res.v = v + ex.segment<2>(DP_X_IDX);
    res.yaw = math::WrapToPi(yaw + ex(YAW_IDX));
    res.omega = omega + ex(OMEGA_IDX);
    res.z1 = z1 + ex(Z1_IDX);
    res.z2 = z2 + ex(Z2_IDX);
    res.R1 = R1 + ex(R1_IDX);
    res.R2 = R2 + ex(R2_IDX);
    return res;
  }

  NeSionState_t& operator+=(const Vector10d_t ex)
  {
    *this = *this + ex;
    return *this;
  }

  // 广义减法重载
  // 输出为误差状态或等同的小量
  Vector10d_t operator-(const NeSionState_t& other) const
  {
    // 只有YAW的操作有所区别，其他都是普通的减法
    Vector10d_t ex;
    ex.segment<2>(P_X_IDX) = p - other.p;
    ex.segment<2>(DP_X_IDX) = v - other.v;
    ex(YAW_IDX) = math::WrapToPi(yaw - other.yaw);
    ex(OMEGA_IDX) = omega - other.omega;
    ex(Z1_IDX) = z1 - other.z1;
    ex(Z2_IDX) = z2 - other.z2;
    ex(R1_IDX) = R1 - other.R1;
    ex(R2_IDX) = R2 - other.R2;
    return ex;
  }
};

/**
 * @brief Sion 模型对应的轨迹预测器
 *
 * 继承自
 * NeAimPredictorBase，用于将当前固化的名义状态打包，带入并发安全的轨迹生成阶段。
 * 通过覆写 Predict 方法，使用给定的推演时差和当前的 IMU 数据重新计算最优的 Yaw
 * 和 Pitch 期望值。
 */
class NeSionAimPredictor : public interfaces::NeAimPredictorBase
{
public:
  NeSionAimPredictor(std::chrono::steady_clock::time_point cap_stamp,
                     const NeSionState_t&                  state)
      : interfaces::NeAimPredictorBase(cap_stamp, cap_stamp), state_(state),
        is_init_predicted_(false)
  {
  }

  virtual ~NeSionAimPredictor() = default;

  /**
   * @brief 初始化预测器（包含全量积分运算等准备工作）
   */
  bool Init() override;

  /**
   * @brief 在预测窗口执行状态转移和视线解算
   */
  void Predict(double                         dt,
               const interfaces::NeImuData_t& imu_data,
               Eigen::Vector3d&               target_position,
               double&                        target_yaw,
               Eigen::Vector3d&               target_velocity) const override;

private:
  mutable NeSionState_t state_;    // 固化的状态副本，保证线程安全
  mutable bool is_init_predicted_; // 是否已经执行了针对历史IMU的预测积分
};

class NeSionModel final
{
  friend class NeSionAimPredictor;
  friend struct SionTestAccess; // [AI实现] 离线校验过程噪声与混合协方差

private:
  using ErrorState_t = Eigen::Matrix<double, 10, 1>;
  using ErrorStateMat_t = Eigen::Matrix<double, 10, 10>;
  using MeasurementNoiseCov_t = Eigen::Matrix<double, 4, 4>;
  using Measurement_t = Eigen::Vector4d;
  using AccDate_t = Eigen::Vector2d;
  using NePeriodicNumber_t = NePeriodicNumber<4>;
  using HJac_t = Eigen::Matrix<double, 4, 10>;
  using K_t = Eigen::Matrix<double, 10, 4>;

public:
  explicit NeSionModel(const interfaces::NeArmors3D_t& init_armors);
  ~NeSionModel() = default;

  // 考虑加速度的预测
  void Predict(const interfaces::NeImuData_t& imu_data, const double dt);

  // 不考虑加速度的预测
  void Predict(const double dt);

  // 更新状态，输入3D装甲数据
  void Update(const interfaces::NeArmors3D_t& armors);

  // === [AI实现] 开始 ===
  enum class FilterPhase { INIT_MULTI_HYPOTHESIS, IMM_TRACKING };
  using Weights = std::array<double, 3>;

  NeSionState_t GetState() const { return fused_state_; } // [AI实现]
  FilterPhase GetPhase() const { return phase_; } // [AI实现]
  Weights GetModeProbs() const { return mode_probs_; } // [AI实现]
  double GetNis() const { return last_nis_; } // [AI实现]
  double GetMotionCovStd() const { return motion_cov_std_; } // [AI实现]
  // === [AI实现] 结束 ===

  Measurement_t Measure(const NePeriodicNumber_t id, const NeSionState_t& x)
  {
    Measurement_t z;
    h(id, x, z);
    return z;
  }

  // === [AI实现] 开始 ===
  // 兼容原诊断接口，冷启动时返回 -1，跟踪时返回最大概率模式。
  int GetModelIdx() const // [AI实现]
  {
    if (phase_ == FilterPhase::INIT_MULTI_HYPOTHESIS)
      return -1;
    return std::max_element(mode_probs_.begin(), mode_probs_.end()) -
           mode_probs_.begin();
  }

  double GetModelCurrentVarA() const // [AI实现]
  {
    return models_[std::max(0, GetModelIdx())].current_var_a;
  }

  double GetModelCurrentVarBeta() const // [AI实现]
  {
    return models_[std::max(0, GetModelIdx())].current_var_beta;
  }
  // === [AI实现] 结束 ===

  static std::string GetName() { return "SionModel"; }

private:
  struct ModelStatus_t
  {
    struct
    {
      NeSionState_t   x;      // 当前名义状态
      NeSionState_t   x_pred; // 预测状态
      ErrorStateMat_t eP = ErrorStateMat_t::Zero(); // [AI实现] 误差状态预测协方差
    } esikf_data;

    double cumulative_cost = 0; // 累积代价，用于多模型评估
    size_t update_count = 0;    // 更新计数器，用于判断何时进行多模型评估

    // === [AI实现] 开始 ===
    double current_var_a = 2.5;   // 冷启动平移谱密度
    double current_var_beta = 15; // 冷启动角加速度谱密度
    double log_likelihood = 0;
    bool matched = false;
    // === [AI实现] 结束 ===

    int  divergence_count = 0; // 连续发散计数器
    bool is_diverged = false;  // 是否发散的标志

    double last_nis = 0;
  };
  using Models_t = std::array<ModelStatus_t, 3>;

  /* === 工具函数区，这里的函数只依赖参数和全局状态 === */

  // 这里的私有函数除模型状态信息ModelState_e之外，不应该访问任何成员变量，输入输出都通过参数传递
  // 以便编写观测器逻辑时，可以把每个函数当作独立的工具函数从而减少耦合

  // 预测状态
  static void predictState(const double        dt,
                           const NeSionState_t x,
                           const AccDate_t&    a,
                           NeSionState_t&      x_pred);
  // 计算过程噪声协方差矩阵Q
  void computeQ(double dt, double var_a, double var_beta, ErrorStateMat_t& Q);
  // 计算测量噪声协方差矩阵R
  void computeR(MeasurementNoiseCov_t& R);
  // 计算预测雅克比（误差状态）
  void computeF(double dt, ErrorStateMat_t& F);
  // 观测方程h及其重载（含速度计算）
  static void
  h(const NePeriodicNumber_t id, const NeSionState_t& x, Measurement_t& z);
  static void h(const NePeriodicNumber_t id,
                const NeSionState_t&     x,
                Measurement_t&           z,
                Eigen::Vector3d&         v);

  // 计算H 这里的x有两种可能的取值
  // 1. 名义变量预测结果x_hat
  // 2. 迭代更新过程中不断更新的x
  // 其实这俩也没必要分这么清吧
  void computeH(const NePeriodicNumber_t id, const NeSionState_t& x, HJac_t& H);

  // ID匹配
  // cost 是对数似然代价，这里懒得写那么长了
  bool matchID(const interfaces::NeArmors3D_t::Armor3D_t& armor,
               const Measurement_t&                       z,
               const NeSionState_t&                       x_pred,
               const ErrorStateMat_t&                     eP,
               NePeriodicNumber_t&                        matched_id,
               double&                                    cost,
               double&                                    nis);

  /* === 统合函数区，这里的函数依赖上面的工具函数 === */

  void initializeModel(const interfaces::NeArmors3D_t& init_armors,
                       Models_t&                       models);

  // 单词预测更新函数，给定加速度数据、预测时间和模型状态，输出预测状态并更新预测协方差
  void predictAndUpdateOnce(const interfaces::NeImuData_t& imu_data,
                            const double                   dt,
                            const AccDate_t&               a,
                            ModelStatus_t&                 model);

  // === [AI实现] 开始 ===
  using Armor = interfaces::NeArmors3D_t::Armor3D_t;
  void updateOnce(const Armor& armor, ModelStatus_t& model, bool lock_radius);
  void updateStaticVariance(const Armor& armor);
  NeSionState_t meanState(const Weights& weights) const;
  void mix(double dt);
  void updateProbabilities();
  void selectHypothesis();
  bool outsideBounds(const NeSionState_t& state) const;
  // === [AI实现] 结束 ===

  struct Params_t
  {
    void LoadParam()
    {
      auto param = NV_PARAM["auto_aim"]["tracker_3d"]["sion_model"];

      // 初始参数
      init_R = param["init_R"].as<double>();
      init_omega = param["init_omega"].as<double>();
      init_max_count_value = param["init_max_count_value"].as<int>(10); // [AI实现]
      init_alpha = param["init_alpha"].as<double>(0.2); // [AI实现]

      // === [AI实现] 开始 ===
      // 旧版 var_z、var_R 的量纲与时间常数不同，缺省时使用新默认值。
      auto positive = [&](const char* key, double fallback) {
        const double value = param[key].as<double>(fallback);
        return std::isfinite(value) && value > 0 ? value : fallback;
      };
      tau_z = positive("tau_z", 0.2);
      tau_R = positive("tau_R", 0.8);
      mode_a = {positive("m0_S_a", 0.12), positive("m1_S_a", 18.0),
                positive("m2_S_a", 2.5)};
      mode_beta = {positive("m0_S_beta", 0.15), positive("m1_S_beta", 1.5),
                   positive("m2_S_beta", 50.0)};
      // === [AI实现] 结束 ===
      omega_dead_band = param["omega_dead_band"].as<double>();

      // 发散检测参数
      max_divergence_count = param["max_divergence_count"].as<int>();
      max_R = param["max_R"].as<double>();
      min_R = param["min_R"].as<double>();
      max_omega = param["max_omega"].as<double>();

      // 参数合理性检查
      if (init_R <= 0)
      {
        NV_ERROR("Initial radius should be positive! Current value: {}",
                 init_R);
        abort();
      }
      if (init_max_count_value <= 0)
      {
        NV_ERROR(
            "Initial max count value should be positive! Current value: {}",
            init_max_count_value);
        abort();
      }
      if (init_alpha < 0 || init_alpha > 1)
      {
        NV_ERROR("Initial alpha should be in [0, 1]! Current value: {}",
                 init_alpha);
        abort();
      }
    }

    double init_R = 0.3;              // 初始半径，单位米
    double init_omega = 5.0;          // 初始角速度，单位rad/s，正反转初始化
    int init_max_count_value = 10; // [AI实现] 冷启动有效更新次数
    double init_alpha = 0.4;          // 累积代价的低通滤波系数，越大越重视历史

    /* === ESIKF === */

    // === [AI实现] 开始 ===
    double tau_z, tau_R;
    Weights mode_a, mode_beta;
    // === [AI实现] 结束 ===

    size_t max_iter = 5;   // ESIKF 最大更新迭代次数
    double epsilon = 1e-4; // ESIKF 更新迭代收敛阈值

    // 低角速度死区
    // 由于在角速度极低时，半径不可观测，可以设置一个死区，在角速度过低时不更新半径
    double omega_dead_band = 0.1; // 一定是一个正值

    /* === 发散检测参数 === */

    // 连续多少帧发散就认为模型发散了
    int max_divergence_count = 5;
    // 最大可接受半径，单位米
    double max_R = 0.6;
    // 最小可接受半径，单位米
    double min_R = 0.1;
    // 最大可接受角速度，包括反向，单位rad/s
    double max_omega = 25.0;

  } params_;

  // === [AI实现] 开始 ===
  FilterPhase phase_ = FilterPhase::INIT_MULTI_HYPOTHESIS;
  Models_t models_{};
  NeSionState_t fused_state_;
  Weights mode_probs_{1, 0, 0};
  double ema_static_z_var_ = 1e-4;
  double ema_static_rad_var_ = 1e-4;
  double last_nis_ = 0;
  double motion_cov_std_ = 0;
  bool initialized_ = false;
  // === [AI实现] 结束 ===
};

} // namespace sion

} // namespace ne_vision
