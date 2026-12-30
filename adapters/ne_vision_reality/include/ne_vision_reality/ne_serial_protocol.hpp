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
// 串口协议

#pragma once

#include <cstdint>

namespace ne_vision_reality
{

// 定义串口协议
#pragma pack(push, 1)
struct GimbalInputProtocol_t
{
  // 下面分别是：四元数，角速度，加速度
  // 坐标系为 x 向前，y 向左，z 向上（右手系），与 IMU 坐标系一致
  float q[4];
  float gyro[3];
  float acc[3];

  // 我们的颜色和弹速
  char  our_color = 'R';
  float bullet_speed = 20;
};
struct GimbalControlProtocol_t
{
  // 自瞄状态
  // bit 0: 自瞄状态工作是否正常（1 正常 0 失效）
  // bit 1: 轨迹有效性（1 轨迹有效可参考 0
  // 轨迹无效，轨迹无效一般是没有跟踪到目标）
  uint8_t state;

  // 期望轨迹，注意：相对IMU系，未考虑ROLL
  float yaw;
  float pitch;
  float yaw_v;
  float pitch_v;

  // 命中范围
  // 假设上述期望位置为原点
  // 角度为 -yaw_right_offset  ~ yaw_left_offset
  //       -pitch_down_offset ~ pitch_up_offset
  // 控制端跟踪误差以原点为中心，在上述矩形区域内理论可以打中
  // 否则就理论打不中
  float yaw_left_offset;
  float yaw_right_offset;
  float pitch_up_offset;
  float pitch_down_offset;
};
#pragma pack(pop)

} // namespace ne_vision_reality
