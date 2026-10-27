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
// Isla：MINCO 样条优化器，具体见文档

#pragma once

#include "3rds/spline_trajectory/SplineTrajectory.hpp"
#include "ne_vision/utils/ne_debug.hpp"
#include "ne_vision/utils/ne_math.hpp"
#include <memory>
#include <cassert>
#include <vector>

namespace ne_vision
{

struct NeIslaPlannerConfig_t
{

  inline unsigned int GetSampleNumSum() const
  {
    return (waypoint_num - 1) * sample_num + waypoint_num;
  }

  inline double GetMaxTime() const { return waypoint_T * (waypoint_num - 1); }

  // 轨迹参数：
  // 注意：规划时间区域为 [0, waypoint_T * (waypoint_num - 1)]
  //      需要确保足够的规划时间以覆盖可能的突变，但要避免过度增加长度

  // 路点数量：轨迹数量为 waypoint_num - 1
  //         必须为大于等于 2 的整数
  unsigned int waypoint_num = 20;

  // 路点间隔：每个路点之间的时间间隔
  //         必须为大于 0 的浮点数
  double waypoint_T = 0.01; // s

  // 采样数：一个间隔里边采样多少次
  //       数字越大效果越好，但计算量也越大
  //       不包括路点
  //       总采样数为：(路点数 - 1) * 采样数 + 路点数
  unsigned int sample_num = 20;

  double w_p_yaw = 1;           // yaw 代价系数
  double w_p_pitch = 1;         // pitch 代价系数
  double w_a_yaw = 0.000001;    // yaw 加速度代价系数
  double w_a_pitch = 0.0000001; // pitch 加速度代价系数

  // 上次轨迹有效时间，本次上次执行时间差超过次值时不从上次轨迹推导初始值
  // 应当小于等于最长轨迹时间
  double last_traj_valid_delta = 0.1;
};

// 管理和快捷获取轨迹
struct NeIslaPlannerTraj_t
{
  struct State_t
  {
    double p_yaw = 0.0;   // yaw 位置
    double v_yaw = 0.0;   // yaw 速度
    double a_yaw = 0.0;   // yaw 加速度
    double p_pitch = 0.0; // pitch 位置
    double v_pitch = 0.0; // pitch 速度
    double a_pitch = 0.0; // pitch 加速度
  };

  bool GetState(double t, State_t& state) const
  {
    NV_ASSERT(t >= 0.0 && t <= max_time_s &&
              "Time t should be in [0, max_time_s]");

    if (!s.isValid())
      return false;

    auto v = s.polynomial().evaluateDerivatives<2>(t);
    // 仅归一化输出位置；速度和加速度来自连续样条，不能随角度跳变翻转。
    // 内部样条保留展开角度，以供下一轮规划连续复用。
    state.p_yaw = math::WrapToPi(v[0][0]);
    state.v_yaw = v[1][0];
    state.a_yaw = v[2][0];
    state.p_pitch = math::WrapToPi(v[0][1]);
    state.v_pitch = v[1][1];
    state.a_pitch = v[2][1];
    return true;
  }

  double max_time_s = 0.0;

  SplineTrajectory::CubicSplineND<2> s;
};

// 该函数通过时间获取轨迹点数据，这种方式比直接离散读如通用
// 时间从0开始，并非从某一时间戳开始，需要保证范围内都存在值，请注意做处理
using NeIslaPlannerRefTrajFunc = std::function<Eigen::Vector2d(double)>;

class NeIslaPlanner
{

private:
  using MINCO = SplineTrajectory::CubicSplineND<2>;

public:
  explicit NeIslaPlanner(const NeIslaPlannerConfig_t& config);
  ~NeIslaPlanner();

  // 进行规划
  // ref_traj_func 参考轨迹函数
  // this_last_delta 上次预期云台执行时间与当次云台预期执行时间的差
  // default_state 默认状态 [yaw, yaw速度, pitch, pitch速度]；
  // 没有上次样条或超过上轮可信时间时使用，单位为 rad、rad/s。
  // res_traj 输出轨迹
  bool Plan(const NeIslaPlannerRefTrajFunc& ref_traj_func,
            const double                    this_last_delta,
            const Eigen::Vector4d&          default_state,
            NeIslaPlannerTraj_t&            res_traj);

  void ResetLastSpline() { is_last_s_valid_ = false; }

private:
  // 计算 F_raw 矩阵的一列；单轴 u = [p0, v0, q1, ..., qN, vN]^T。
  Eigen::VectorXd computeFrawCol(const Eigen::VectorXd& u);

  NeIslaPlannerConfig_t config_;
  // 当前和上次的MINCO样条
  std::shared_ptr<MINCO> curr_s_sptr_;
  std::shared_ptr<MINCO> last_s_sptr_;

  // 上次样条是否有效，比如如果目标切换了，就需要重新初始化，上次的就无效了
  bool is_last_s_valid_ = false;

  // 间隔时间向量
  std::vector<double> durations_;

  // 采样点时间向量，从0开始
  std::vector<double> sample_stamps_;

  // 记录QR
  Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr_yaw_;
  Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr_pitch_;

  // 保存预计算B矩阵
  Eigen::MatrixXd yaw_B_;
  Eigen::MatrixXd pitch_B_;
};
} // namespace ne_vision
