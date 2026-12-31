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
// Auto-aiming module 实现

#include <memory>
#include <cmath>
#include <mutex>

#include "ne_vision/ne_auto_aim.hpp"
#ifdef NV_ENABLE_RERUN
#include "ne_vision/debug/ne_rerun_toolkit.hpp"
#endif
#include "ne_vision/interfaces/ne_frame_input.hpp"
#include "ne_vision/interfaces/ne_gimbal_control_ref.hpp"
#include "ne_vision/ne_channals.hpp"
#include "ne_vision/utils/ne_log.hpp"
#include "ne_vision/utils/ne_param.hpp"

namespace ne_vision
{

/* === PUBLIC === */

NeAutoAim::NeAutoAim() { result_sPtr_ = std::make_shared<NeAutoAimResult_t>(); }

NeAutoAim::~NeAutoAim() { Stop(); }

// === [AI实现] 开始 ===
// 无设备时钟的旧调用方仍使用主机时刻。
void NeAutoAim::UpdateFrame(const cv::Mat& frame, std::string camera_name)
{
  UpdateFrame(frame, std::move(camera_name), std::chrono::steady_clock::now());
}

// [AI实现] 将驱动给出的曝光中点原样传入图像通道。
void NeAutoAim::UpdateFrame(const cv::Mat& frame, std::string camera_name,
                            std::chrono::steady_clock::time_point cap_stamp)
{
  if (!is_running_.load(std::memory_order_acquire))
  {
    NV_WARN("AutoAim not running, drop frame");
    return;
  }
  interfaces::NeFrameInput_t msg;
  msg.camera_name = std::move(camera_name);
  msg.cap_stamp = cap_stamp;
  msg.frame = frame;
  NV_CHANNELS.frame_input_sPtr()->Transmit(msg, msg.cap_stamp);
}

// === [AI实现] 结束 ===

void NeAutoAim::UpdateImu(const Eigen::Vector3d&    acc,
                          const Eigen::Vector3d&    gyro,
                          const Eigen::Quaterniond& quat,
                          double                    big_to_small_yaw)
{
  if (!is_running_.load(std::memory_order_acquire))
  {
    NV_WARN("AutoAim not running, drop IMU");
    return;
  }

  interfaces::NeImuData_t msg;
  msg.receive_stamp = std::chrono::steady_clock::now();
  msg.receive_stamp +=
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(imu_later_time_));
  // TODO: 目前先屏蔽加速度
  msg.acc = Eigen::Vector3d(0, 0, 0);
  // msg.acc = acc;
  msg.gyro = gyro;
  msg.quat = quat;
  msg.big_to_small.t() <<
      NV_PARAM["hardware"]["big_to_small"]["t"]["x"].as<double>(0.0),
      NV_PARAM["hardware"]["big_to_small"]["t"]["y"].as<double>(0.0), 0.0;
  msg.big_to_small.q() = Eigen::AngleAxisd(
      big_to_small_yaw, Eigen::Vector3d::UnitZ());
  NV_CHANNELS.imu_data_sPtr()->Transmit(msg, msg.receive_stamp);

  // 激活事件，该事件用于触发2D tracker任务
  NV_CHANNELS.imu_or_2D_msg_event_sPtr()->Transmit(
      interfaces::NeEvent_t{.event = "IMU", .stamp = msg.receive_stamp});
}

void NeAutoAim::UpdateRobotInfo(char our_color, double bullet_velocity)
{
  const bool speed_valid = std::isfinite(bullet_velocity) &&
                           bullet_velocity >= 0.0 && bullet_velocity <= 30.0;
  const bool color_valid = our_color == 'R' || our_color == 'B';
  if (!speed_valid)
  {
    NV_WARN("Invalid bullet_velocity: {}; expected finite value in [0, 30] m/s",
            bullet_velocity);
  }

  if (!color_valid)
  {
    NV_WARN("Invalid our_color: {}; expected ASCII R or B",
            static_cast<unsigned int>(static_cast<unsigned char>(our_color)));
  }
  if (!speed_valid || !color_valid)
    return;

  interfaces::NeRobotState_t msg;
  msg.our_color = our_color;
  msg.bullet_speed = bullet_velocity;
  NV_CHANNELS.robot_state_sPtr()->Transmit(msg);
}

/* === 回调注册 === */

void NeAutoAim::SetGimbalCallback(GimbalCallback_t cb)
{
  std::lock_guard lock(cb_mtx_);
  gimbal_cb_sPtr_ = std::make_shared<GimbalCallback_t>(std::move(cb));
}

/* === 生命周期 === */

void NeAutoAim::Start(const YAML::Node& config)
{
  std::lock_guard lock(startup_mtx_);

  if (is_running_.load(std::memory_order_acquire))
  {
    NV_WARN("NeAutoAim already running");
    return;
  }

  NV_INFO("Starting NeAutoAim");

  if (!NeParam::Instance().LoadFromNode(config))
  {
    NV_ERROR("Aborting: invalid configuration");
    return;
  }

  // 这里保证了在任务构造执行之前，所有的参数都已经加载
  setupTasks();

  // 读取imu_later_time
  imu_later_time_ = NV_PARAM["auto_aim"]["main"]["imu_later_time"].as<double>(
      imu_later_time_);

  // 是否启用debug，如果启用则开启调试线程
  bool debug = task_objs_.rerun_debug_sPtr_->StartWeb();
#ifdef NV_ENABLE_RERUN
  if (NV_PARAM["rerun_debug"]["enable"].as<bool>(false))
  {
    std::string type = NV_PARAM["rerun_debug"]["type"].as<std::string>();
    std::string path = NV_PARAM["rerun_debug"]["path"].as<std::string>();
    std::string name = NV_PARAM["rerun_debug"]["name"].as<std::string>();

    if (type == "online")
      NV_RERUN_REC.Enable(RecType_e::ONLINE, path, name);
    else if (type == "file")
      NV_RERUN_REC.Enable(RecType_e::FILE, path, name);
    else
      NV_WARN("Unknown rerun_debug type: {}, defaulting to online", type);

    debug = true;
  }
#endif
  if (debug)
    tasks_.rerun_debug_uPtr_->Start();

  tasks_.detector_uPtr_->Start();
  tasks_.tracker_2d_uPtr_->Start();
  tasks_.tracker_3d_uPtr_->Start();
  tasks_.ne_planner_uPtr_->Start();
  tasks_.gimbal_result_uPtr_->Start();

  is_running_.store(true, std::memory_order_release);
  NV_INFO("NeAutoAim started");
}

void NeAutoAim::Stop()
{
  // exchange(false) 保证并发 Stop() 只执行一次
  if (!is_running_.exchange(false, std::memory_order_acq_rel))
    return;

  auto stopTask = [](auto& t) {
    if (t)
      t->Stop();
  };
  stopTask(tasks_.detector_uPtr_);
  stopTask(tasks_.tracker_2d_uPtr_);
  stopTask(tasks_.tracker_3d_uPtr_);
  stopTask(tasks_.ne_planner_uPtr_);
  stopTask(tasks_.rerun_debug_uPtr_);
  task_objs_.rerun_debug_sPtr_->StopWeb();
  stopTask(tasks_.gimbal_result_uPtr_);

  stop_cv_.notify_all();
  NV_INFO("NeAutoAim stopped");
}

/* === 非回调轮询接口 === */

void NeAutoAim::GetResult(NeAutoAimResult_t& result) const
{
  std::lock_guard lock(result_mtx_);
  auto            ptr = result_sPtr_;
  if (ptr)
    result = *ptr;
}

/* === 主线程阻塞 === */

void NeAutoAim::Spin()
{
  std::unique_lock lock(stop_mtx_);
  stop_cv_.wait(
      lock, [this] { return !is_running_.load(std::memory_order_acquire); });
}

/* === PRIVATE === */

void NeAutoAim::updateResult()
{
  interfaces::NeGimbalControlRef_t msg;

  auto new_result = std::make_shared<NeAutoAimResult_t>();

  if (!NV_CHANNELS.gimbal_control_ref_sPtr()->Receive(msg))
  {
    new_result->state = NeAutoAimState_e::IDLE;
  }
  else if (!msg.valid)
  {
    new_result->state = NeAutoAimState_e::IDLE;
  }
  else
  {
    new_result->state = NeAutoAimState_e::AIMING;
    new_result->control_ref.yaw = msg.yaw_ref;
    new_result->control_ref.pitch = msg.pitch_ref;
    new_result->control_ref.yaw_v = msg.yaw_v_ref;
    new_result->control_ref.pitch_v = msg.pitch_v_ref;

    // 按字段传递可达范围，保留表示参考方向已越界的负偏移。
    new_result->reachable_range.yaw_left_offset =
        msg.reachable_range.yaw_left_offset;
    new_result->reachable_range.yaw_right_offset =
        msg.reachable_range.yaw_right_offset;
    new_result->reachable_range.pitch_down_offset =
        msg.reachable_range.pitch_down_offset;
    new_result->reachable_range.pitch_up_offset =
        msg.reachable_range.pitch_up_offset;
  }

  std::lock_guard lock(result_mtx_);
  result_sPtr_ = new_result;

  std::shared_ptr<GimbalCallback_t> cb;
  {
    std::lock_guard lock2(cb_mtx_);
    cb = gimbal_cb_sPtr_;
  }
  if (cb && *cb)
    (*cb)(*new_result);
}

void NeAutoAim::setupTasks()
{
  task_objs_.detector_sPtr_ = std::make_shared<NeDetector>("detector");
  tasks_.detector_uPtr_ =
      std::make_unique<NeTask>(task_objs_.detector_sPtr_->GetName(),
                               NeTaskType_e::WAIT_FOR_CHANNEL_DATA,
                               NV_CHANNELS.frame_input_sPtr(),
                               task_objs_.detector_sPtr_.get(),
                               &NeDetector::Detect);

  task_objs_.tracker_2d_sPtr_ = std::make_shared<NeTracker2D>("tracker_2D");
  tasks_.tracker_2d_uPtr_ =
      std::make_unique<NeTask>(task_objs_.tracker_2d_sPtr_->GetName(),
                               NeTaskType_e::WAIT_FOR_CHANNEL_DATA,
                               NV_CHANNELS.imu_or_2D_msg_event_sPtr(),
                               task_objs_.tracker_2d_sPtr_.get(),
                               &NeTracker2D::Tarck2D);

  task_objs_.tracker_3d_sPtr_ = std::make_shared<NeTracker3D>("tracker_3D");
  tasks_.tracker_3d_uPtr_ =
      std::make_unique<NeTask>(task_objs_.tracker_3d_sPtr_->GetName(),
                               NeTaskType_e::WAIT_FOR_CHANNEL_DATA,
                               NV_CHANNELS.armor3d_sPtr(),
                               task_objs_.tracker_3d_sPtr_.get(),
                               &NeTracker3D::Track);

  task_objs_.ne_planner_sPtr_ = std::make_shared<NePlanner>("ne_planner");
  tasks_.ne_planner_uPtr_ =
      std::make_unique<NeTask>(task_objs_.ne_planner_sPtr_->GetName(),
                               NeTaskType_e::WAIT_FOR_INTERVAL,
                               2ms,
                               task_objs_.ne_planner_sPtr_.get(),
                               &NePlanner::Plan);

  task_objs_.rerun_debug_sPtr_ = std::make_shared<NeRerunDebug>("rerun_debug");
  tasks_.rerun_debug_uPtr_ =
      std::make_unique<NeTask>(task_objs_.rerun_debug_sPtr_->GetName(),
                               NeTaskType_e::WAIT_FOR_INTERVAL,
                               16ms,
                               task_objs_.rerun_debug_sPtr_.get(),
                               &NeRerunDebug::DebugTask);

  // gimbal_result: 监听 gimbal_control_ref channel，驱动结果更新与云台回调
  tasks_.gimbal_result_uPtr_ =
      std::make_unique<NeTask>("gimbal_result",
                               NeTaskType_e::WAIT_FOR_CHANNEL_DATA,
                               NV_CHANNELS.gimbal_control_ref_sPtr(),
                               this,
                               &NeAutoAim::updateResult);
}
} // namespace ne_vision
