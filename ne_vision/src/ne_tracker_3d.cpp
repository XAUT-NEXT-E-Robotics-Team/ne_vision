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

#include <chrono>
#include <string>

#include "ne_vision/tracker/ne_tracker_3d.hpp"
#include "ne_vision/models/ne_sion_model.hpp"
#include "ne_vision/utils/ne_debug.hpp"
#include "ne_vision/utils/ne_log.hpp"
#include "ne_vision/ne_channals.hpp"

// 不同类型的车用不同类型的模型来跟踪，这些宏定义用来判断
#define IS_SION_MODEL(aim_str)                                                 \
  (aim_str == "1" || aim_str == "2" || aim_str == "3" || aim_str == "4" ||     \
   aim_str == "7")

namespace ne_vision
{

NeTracker3D::NeTracker3D(const std::string& name)
    : name_(name), armors_3d_c_sPtr_(NV_CHANNELS.armor3d_sPtr()),
      imu_data_c_sPtr_(NV_CHANNELS.imu_data_sPtr()),
      aim_state_c_sPtr_(NV_CHANNELS.aim_state_sPtr())
{
  NV_ASSERT(armors_3d_c_sPtr_ != nullptr && imu_data_c_sPtr_ != nullptr &&
            aim_state_c_sPtr_ != nullptr &&
            "armors_3d_c_sPtr_, imu_data_c_sPtr_, and aim_state_c_sPtr_ cannot "
            "be nullptr");

  last_cap_stamp_ = std::chrono::steady_clock::now();
}

void NeTracker3D::Track()
{
  NeAimState_t aim_state_o;

  NeArmors3D_t armors_3d_i_;
  NeImuData_t  imu_data_i_;

  if (!armors_3d_c_sPtr_->Receive(armors_3d_i_))
  {
    NV_WARN("No 3D armor data received, skipping tracking");
    return;
  }

  // 更新当前IMU数据
  imu_data_i_ = armors_3d_i_.imu_data;

  // 0. 计算dt
  auto this_cap_stamp = armors_3d_i_.cap_stamp;

  const double dt =
      std::chrono::duration<double>(this_cap_stamp - last_cap_stamp_).count();
  last_cap_stamp_ = this_cap_stamp;

  // 1. 空闲判断：
  //    如果超过一定时间没有观测到装甲板了，把跟踪器删了，防止下次初始化异常
  auto now = std::chrono::steady_clock::now();
  if (now - last_detected_stamp_ >
      std::chrono::duration<double>(param_.idle_time))
  {
    current_tracking_aim_ = "NULL";
    model_ = std::monostate{};
  }

  // 如果观测到了，则更新最后观测到装甲板的时间点
  if (!armors_3d_i_.armors.empty())
    last_detected_stamp_ = now; // 更新最后观测到装甲板的时间点

  // 只有实际观测到新目标时才切换，丢帧时沿用原模型预测。
  const bool target_changed = !armors_3d_i_.armors.empty() &&
                              current_tracking_aim_ != armors_3d_i_.aim_id;
  if (target_changed)
  {
    if (IS_SION_MODEL(armors_3d_i_.aim_id))
    {
      // Sion
      model_ = sion::NeSionModel(armors_3d_i_);
    }
    else
    {
      NV_WARN("No tracer handle this type of aim: {}", armors_3d_i_.aim_id);
    }

    // 更新当前跟踪的目标
    current_tracking_aim_ = armors_3d_i_.aim_id;
  }

  // 分门别类观测
  if (IS_SION_MODEL(current_tracking_aim_))
  {
    try
    {
      auto& sion = std::get<sion::NeSionModel>(model_);

      // 初始化已使用本帧观测，直接发布初始状态。
      if (!target_changed)
      {
        sion.Predict(imu_data_i_, dt);
        sion.Update(armors_3d_i_);
      }

      auto state = sion.GetState();
      // === [AI实现] 开始 ===
      auto& debug = aim_state_o.debug;
      const auto probs = sion.GetModeProbs();
      debug.imm_phase = static_cast<int>(sion.GetPhase());
      debug.imm_mu0 = probs[0];
      debug.imm_mu1 = probs[1];
      debug.imm_mu2 = probs[2];
      debug.model_nis = sion.GetNis();
      debug.motion_cov_std = sion.GetMotionCovStd();
      // === [AI实现] 结束 ===
      for (int id = 0; id < 4; ++id)
      {
        auto z = sion.Measure(id, state);
        aim_state_o.debug.all_armors.emplace_back(z(sion::MEASURE_X_IDX),
                                                  z(sion::MEASURE_Y_IDX),
                                                  z(sion::MEASURE_Z_IDX),
                                                  z(sion::MEASURE_YAW_IDX));
        aim_state_o.debug.model_dis =
            std::sqrt(std::pow(state.p.norm(), 2) +
                      std::pow((state.z1 + state.z2) / 2, 2));
        aim_state_o.debug.model_yaw = state.yaw;
        aim_state_o.debug.model_omega = state.omega;
      }

      // Init() 会将 cap_stamp 处的状态积分到可用的最新 IMU 时间。
      // 注意：需要在planner里调用Init()，不是这里
      aim_state_o.aim_predictor = std::make_shared<sion::NeSionAimPredictor>(
          armors_3d_i_.cap_stamp, sion.GetState());

      // 目标存在
      aim_state_o.has_target = true;
    }
    catch (std::bad_variant_access&)
    {
      NV_ASSERT(0 && "Model type is not same as aim model type!");
    }
  }
  else
  {
    aim_state_o.has_target = false;
    aim_state_o.aim_predictor = nullptr;
  }
  // === [AI实现] 开始 ===
  aim_state_o.cap_imu_data = imu_data_i_;
  aim_state_o.has_cap_imu = imu_data_i_.receive_stamp == this_cap_stamp;
  // === [AI实现] 结束 ===
  aim_state_o.armor_id = current_tracking_aim_;
  aim_state_o.cap_stamp = armors_3d_i_.cap_stamp;
  aim_state_c_sPtr_->Transmit(aim_state_o, aim_state_o.cap_stamp);
}

} // namespace ne_vision
