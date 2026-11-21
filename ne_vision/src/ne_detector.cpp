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
// Detect through the selected backend and publish 2D armor results.

#include "ne_vision/detector/ne_detector.hpp"

#include <exception>

#include "ne_vision/utils/ne_debug.hpp"
#include "ne_vision/utils/ne_log.hpp"
#include "ne_vision/ne_channals.hpp"

namespace ne_vision
{

NeDetector::NeDetector(const std::string& name) : name_(name)
{
  input_c_sPtr_ = NV_CHANNELS.frame_input_sPtr();
  armors_2d_c_sPtr_ = NV_CHANNELS.armor2d_sPtr();

  NV_ASSERT(input_c_sPtr_ != nullptr && armors_2d_c_sPtr_ != nullptr &&
            "input_c_sPtr_ and armor_2d_c_sPtr_ cannot be nullptr");

  try
  {
    backend_uPtr_ = CreateDetectorBackend();
  }
  catch (const std::exception& e)
  {
    NV_ERROR("Failed to create detector backend: {}", e.what());
  }
}

NeDetector::~NeDetector() = default;

void NeDetector::Detect()
{
  NV_ASSERT(input_c_sPtr_ != nullptr && armors_2d_c_sPtr_ != nullptr &&
            "input_c_sPtr_ and armor_2d_c_sPtr_ cannot be nullptr");

  NV_ASSERT(backend_uPtr_ != nullptr &&
            "backend_uPtr_ is nullptr, please check the backend creation");
  if (!backend_uPtr_)
    return;

  if (!input_c_sPtr_->Receive(frame_i_))
  {
    NV_WARN("Input frame is empty");
    return;
  }

  interfaces::NeRobotState_t robot_state;
  NV_CHANNELS.robot_state_sPtr()->Receive(robot_state);

  // 只读访问，不拷贝图像（frame_i_ 在本函数内一直有效）
  const cv::Mat&         frame = frame_i_.frame.View();
  NeDetectorBackendRes_t res;
  if (!backend_uPtr_->Detect(frame, robot_state.our_color, res))
  {
    NV_ERROR("Detection failed in backend");
  }

  NeArmors2D_t armors_2d;
  armors_2d.cap_stamp = frame_i_.cap_stamp;
  armors_2d.frame_height = frame.rows;
  armors_2d.frame_width = frame.cols;
  armors_2d.our_color = robot_state.our_color;

  for (const auto& armor : res.armors)
  {
    NeArmors2D_t::Armor_t armor_2d;
    armor_2d.armor_id = armor.armor_id;
    armor_2d.armor_color = armor.armor_color;
    armor_2d.center = armor.center;
    armor_2d.LT = armor.LT;
    armor_2d.LB = armor.LB;
    armor_2d.RT = armor.RT;
    armor_2d.RB = armor.RB;
    armors_2d.armors.push_back(armor_2d);
  }

  armors_2d_c_sPtr_->Transmit(armors_2d, armors_2d.cap_stamp);

  // 发送2D识别事件，给tracker_2d触发同步
  NV_CHANNELS.imu_or_2D_msg_event_sPtr()->Transmit(
      interfaces::NeEvent_t{.event = "2D", .stamp = armors_2d.cap_stamp});
}

} // namespace ne_vision
