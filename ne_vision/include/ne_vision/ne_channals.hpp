///////////////////////////////////////////////////////////
//                                                       //
//                        .           .:-:               //
//                        :-:             :-::           //
//                      -----          .:---.            //
//                    .-------.     .:-----:             //
//                   :---------. .:-------.              //
//                  :--------------------.               //
//                 ---------------------                 //
//                .-------:. :---------:                 //
//               :-----:.     .-------.                  //
//              .:---:         .-----.                   //
//             .:-:.              :-:                    //
//           .-:.                  .                     //
//          .:                                           //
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
// 这里保存所有的channel，方便各个任务随意调用
// 外部也可以调用获取数据哦
//

#pragma once

#include <memory>

#include "ne_vision/utils/ne_channel.hpp"

#include "ne_vision/interfaces/ne_aim_state.hpp"
#include "ne_vision/interfaces/ne_armors_2d.hpp"
#include "ne_vision/interfaces/ne_armors_3d.hpp"
#include "ne_vision/interfaces/ne_frame_input.hpp"
#include "ne_vision/interfaces/ne_imu_data.hpp"
#include "ne_vision/interfaces/ne_gimbal_control_ref.hpp"
#include "ne_vision/interfaces/ne_robot_state.hpp"
#include "ne_vision/interfaces/ne_event.hpp"

namespace ne_vision
{

class NeChannels
{
public:
  static NeChannels& GetInstance()
  {
    static NeChannels instance;
    return instance;
  }

  NeChannels(const NeChannels&) = delete;
  NeChannels& operator=(const NeChannels&) = delete;

  NeChannels(NeChannels&&) = delete;
  NeChannels& operator=(NeChannels&&) = delete;

  // 便捷指针获取
  auto frame_input_sPtr() const { return frame_input_sPtr_; }
  auto armor2d_sPtr() const { return armor2d_sPtr_; }
  auto imu_data_sPtr() const { return imu_data_sPtr_; }
  auto armor3d_sPtr() const { return armor3d_sPtr_; }
  auto aim_state_sPtr() const { return aim_state_sPtr_; }
  auto gimbal_control_ref_sPtr() const { return gimbal_control_ref_sPtr_; }
  auto robot_state_sPtr() const { return robot_state_sPtr_; }
  auto imu_or_2D_msg_event_sPtr() const { return imu_or_2D_msg_event_sPtr_; }

private:
  NeChannels()
  {
    frame_input_sPtr_ = std::make_shared<NeChannel<interfaces::NeFrameInput_t>>(
        "frame_input", NeChannelType_e::KEEP_ON_READ, 100);
    armor2d_sPtr_ = std::make_shared<NeChannel<interfaces::NeArmors2D_t>>(
        "armor2d", NeChannelType_e::KEEP_ON_READ, 100);
    imu_data_sPtr_ = std::make_shared<NeChannel<interfaces::NeImuData_t>>(
        "imu_data", NeChannelType_e::KEEP_ON_READ, 100);
    armor3d_sPtr_ = std::make_shared<NeChannel<interfaces::NeArmors3D_t>>(
        "armor3d", NeChannelType_e::KEEP_ON_READ, 8); // [AI实现] 同帧重投影
    aim_state_sPtr_ = std::make_shared<NeChannel<interfaces::NeAimState_t>>(
        // [AI实现] 规划与调试异步，保留最近几帧供调试线程按拍摄时间查找。
        "aim_state", NeChannelType_e::KEEP_ON_READ, 8);
    gimbal_control_ref_sPtr_ =
        std::make_shared<NeChannel<interfaces::NeGimbalControlRef_t>>(
            "gimbal_control_ref", NeChannelType_e::KEEP_ON_READ, 1);
    robot_state_sPtr_ = std::make_shared<NeChannel<interfaces::NeRobotState_t>>(
        "robot_state", NeChannelType_e::KEEP_ON_READ, 1);
    imu_or_2D_msg_event_sPtr_ =
        std::make_shared<NeChannel<interfaces::NeEvent_t>>(
            "imu_or_2D_msg_event", NeChannelType_e::KEEP_ON_READ, 1);
  }

  ~NeChannels() = default;

  std::shared_ptr<NeChannel<interfaces::NeFrameInput_t>> frame_input_sPtr_;
  std::shared_ptr<NeChannel<interfaces::NeArmors2D_t>>   armor2d_sPtr_;
  std::shared_ptr<NeChannel<interfaces::NeImuData_t>>    imu_data_sPtr_;
  std::shared_ptr<NeChannel<interfaces::NeArmors3D_t>>   armor3d_sPtr_;
  std::shared_ptr<NeChannel<interfaces::NeAimState_t>>   aim_state_sPtr_;
  std::shared_ptr<NeChannel<interfaces::NeGimbalControlRef_t>>
      gimbal_control_ref_sPtr_;
  std::shared_ptr<NeChannel<interfaces::NeRobotState_t>> robot_state_sPtr_;
  std::shared_ptr<NeChannel<interfaces::NeEvent_t>> imu_or_2D_msg_event_sPtr_;
};

#define NV_CHANNELS NeChannels::GetInstance()

} // namespace ne_vision
