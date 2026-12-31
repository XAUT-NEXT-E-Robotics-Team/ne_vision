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

#pragma once

#include <opencv2/ml.hpp>
#include <string>
#include <chrono>
#include <optional>
#include "ne_web_debug.hpp"

namespace ne_vision
{

class NeRerunDebug
{
public:
  NeRerunDebug(const std::string& name);
  ~NeRerunDebug() = default;

  std::string GetName() const { return name_; }

  void DebugTask();
  bool StartWeb() { return web_.Start(); }
  void StopWeb() { web_.Stop(); }

private:
  NeWebDebug web_;
  std::string name_;
  int         jpeg_quality_;
  bool        run_once_flag_ = false;

  using Stamp = std::chrono::steady_clock::time_point;
  // 各数据源独立去重；首次数据（包括零时间戳）也允许发送。
  static bool IsNewStamp(Stamp stamp, const std::optional<Stamp>& last)
  {
    return !last || stamp > *last;
  }

  std::optional<Stamp> last_frame_stamp_;
  std::optional<Stamp> last_imu_stamp_;
  std::optional<Stamp> last_armor2d_stamp_;
  std::optional<Stamp> last_armor3d_stamp_;
  std::optional<Stamp> last_aim_state_stamp_;
  std::optional<Stamp> last_control_stamp_;
  std::optional<Stamp> last_status_imu_stamp_;
  std::optional<Stamp> last_status_robot_stamp_;

  struct
  {
    double small_w = 0;
    double small_h = 0;
    double large_w = 0;
    double large_h = 0;
    double outpost_w = 0;
    double outpost_h = 0;

    double thickness = 0.02;

  } armor_info_;
};

} // namespace ne_vision
