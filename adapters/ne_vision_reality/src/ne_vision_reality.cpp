///////////////////////////////////////////////////////////
//                                                       //
//                        .                .:-:          //
//                        :-:              :-::          //
//                      -----          .:---.            //
//                    .-------.     .:-----:             //
//                   :---------. .:-------.              //
//                  :--------------------.               //
//                 ---------------------                 //
//                .-------:. :---------:                 //
//               :-----:.     .-------.                  //
//              .:---:         .-----.                   //
//            .:-:.              :-:                     //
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
// 串口回环性能测试：接收cmd=0x01，立即回环发送cmd=0x02

#include <atomic>
#include <chrono>
#include <thread>
#include <filesystem>
#include <fstream>
#include <map>

#include <yaml-cpp/yaml.h>

#include "ne_serial_driver/ne_serial_driver.hpp"
#include "ne_hik_driver/ne_hik_driver.hpp"
#include "ne_vision/utils/ne_log.hpp"
#include "ne_vision/utils/ne_debug.hpp"
#include "ne_vision/ne_auto_aim.hpp"
#include "ne_vision/utils/ne_math.hpp"
#include "ne_vision/utils/ne_tools.hpp"
#include "ne_vision/utils/ne_task.hpp"
#include "ne_vision/utils/ne_code_profiler.hpp"
#include "ne_vision_reality/ne_serial_protocol.hpp"

// 虚拟云台设置：角度单位为弧度，弹速单位为 m/s。
#define SIM_GIMBAL_YAW          0.0
#define SIM_GIMBAL_PITCH        0.0
#define SIM_GIMBAL_COLOR        'R'
#define SIM_GIMBAL_BULLET_SPEED 20.0

// 虚拟传感发送：固定 roll = 0，角速度、加速度均为零。
void GenerateVirtualSerialData(ne_vision::NeAutoAim* auto_aim)
{
  auto_aim->UpdateRobotInfo(SIM_GIMBAL_COLOR, SIM_GIMBAL_BULLET_SPEED);
  auto_aim->UpdateImu(Eigen::Vector3d::Zero(),
                      Eigen::Vector3d::Zero(),
                      ne_vision::math::EulerToQuaternion(
                          0.0, SIM_GIMBAL_PITCH, SIM_GIMBAL_YAW));
}

int main()
{
  using namespace ne_vision;
  using namespace ne_vision::drivers;
  using namespace ne_vision_reality;

  uint32_t ser_count = 0;

  // 找配置文件
  auto exe_dir = GetExecutableDirStr();
  auto config_path = exe_dir + "/../share/ne_vision_reality/config/config.yaml";

  auto hardware_config_path =
      exe_dir + "/../share/ne_vision_reality/config/hardware.yaml";

  // 初始化自瞄
  NeAutoAim auto_aim;

  // 读参数
  std::string         serial_port;
  BaudRate_e          baud_rate;
  NeHikDriverParams_t hik_params;
  bool                use_sim_serial = false;
  try
  {
    const auto config = YAML::LoadFile(hardware_config_path);
    const auto serial = config["hardware"]["serial"];
    use_sim_serial = serial["use_sim_serial"].as<bool>();
    serial_port = serial["port"].as<std::string>();
    NV_ASSERT(!serial_port.empty() && "hardware.serial.port must not be empty");
    const int baud = serial["baud_rate"].as<int>();
    NV_ASSERT((baud == 9600 || baud == 57600 || baud == 115200 ||
               baud == 230400 || baud == 460800 || baud == 921600) &&
              "Unsupported hardware.serial.baud_rate");
    baud_rate = static_cast<BaudRate_e>(baud);

    const auto camera = config["hardware"]["camera"];
    const std::map<std::string, NeHikPixelFormat_e> pixel_formats = {
        {"AUTO", NeHikPixelFormat_e::AUTO},
        {"MONO8", NeHikPixelFormat_e::MONO8},
        {"BAYER_RG8", NeHikPixelFormat_e::BAYER_RG8},
        {"BAYER_BG8", NeHikPixelFormat_e::BAYER_BG8},
        {"BAYER_GB8", NeHikPixelFormat_e::BAYER_GB8},
        {"BAYER_GR8", NeHikPixelFormat_e::BAYER_GR8},
        {"RGB8", NeHikPixelFormat_e::RGB8},
        {"BGR8", NeHikPixelFormat_e::BGR8},
    };
    const auto format = camera["pixel_format"].as<std::string>();
    NV_ASSERT(pixel_formats.contains(format) &&
              "Unsupported hardware.camera.pixel_format");
    hik_params.pixel_format = pixel_formats.at(format);

    const std::map<std::string, NeHikImageOrientation_e> orientations = {
        {"NORMAL", NeHikImageOrientation_e::NORMAL},
        {"ROTATE_180", NeHikImageOrientation_e::ROTATE_180},
    };
    const auto orientation =
        camera["image_orientation"].as<std::string>();
    NV_ASSERT(orientations.contains(orientation) &&
              "Unsupported hardware.camera.image_orientation");
    hik_params.image_orientation = orientations.at(orientation);

    hik_params.width = camera["width"].as<int>();
    hik_params.height = camera["height"].as<int>();
    hik_params.exposure_us = camera["exposure_us"].as<float>();
    hik_params.gain_db = camera["gain_db"].as<float>();
    hik_params.watchdog_ms = camera["watchdog_ms"].as<int>();
    hik_params.retry_interval_ms = camera["retry_interval_ms"].as<int>();
  }
  catch (const std::exception& e)
  {
    NV_ERROR("Failed to load hardware config from {}: {}",
             hardware_config_path,
             e.what());
    return 1;
  }

  // 初始化串口
  NeSerialDriver serial_driver(serial_port, baud_rate);

  // 相机和相机回调
  NeHikDriver hik_driver(
      "camera",
      [&](cv::Mat& frame, auto stamp) {
        auto_aim.UpdateFrame(frame, "hik_camera");
      },
      hik_params);

  // 串口回调：仅接收数据，真实使用串口时
  auto input_protocol_h =
      serial_driver.NewProtocolHandler<GimbalInputProtocol_t>(0x01);
  input_protocol_h->AddCallBack([&](const auto& msg) {
    NV_PROFILE_BLOCK("Serial RX");
    auto_aim.UpdateImu({msg.acc[0], msg.acc[1], msg.acc[2]},
                       {msg.gyro[0], msg.gyro[1], msg.gyro[2]},
                       {msg.q[0], msg.q[1], msg.q[2], msg.q[3]});
    auto_aim.UpdateRobotInfo(msg.out_color, msg.bullet_speed);
  });

  NeTask virtual_gimbal_task("virtual_gimbal",
                             NeTaskType_e::WAIT_FOR_INTERVAL,
                             std::chrono::milliseconds(10),
                             &auto_aim,
                             GenerateVirtualSerialData);

  // gimbal控制输出回调
  auto_aim.SetGimbalCallback([&](const auto& ref) {
    if (use_sim_serial)
      return;

    NV_PROFILE_BLOCK("Serial TX");
    GimbalControlProtocol_t output_msg;

    if (ref.state == NeAutoAimState_e::AIMING)
      output_msg.state = 0b00000011; // 自瞄状态工作正常，轨迹有效
    else
      output_msg.state = 0b00000001; // 自瞄状态工作正常，轨迹无效

    output_msg.yaw = ref.control_ref.yaw;
    output_msg.pitch = ref.control_ref.pitch;
    output_msg.yaw_v = ref.control_ref.yaw_v;
    output_msg.pitch_v = ref.control_ref.pitch_v;
    // hit_probability未实装，暂置0
    output_msg.hit_probability = 0;

    // 发送失败的具体原因由串口驱动记录。
    serial_driver.TransmitProtocol(0x02, output_msg);
  });

  // 启动
  hik_driver.Open();
  if (!use_sim_serial)
    serial_driver.Open();
  else
    virtual_gimbal_task.Start();
  auto_aim.Start(config_path);
  auto_aim.Spin();

  // 停止
  if (!use_sim_serial)
    serial_driver.Stop();
  else
    virtual_gimbal_task.Stop();
  auto_aim.Stop();
  hik_driver.Stop();

  return 0;
}
