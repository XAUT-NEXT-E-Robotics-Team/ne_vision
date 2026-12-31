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

#include <algorithm>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <vector>
#include <iomanip>
#include <locale>
#include <limits>
#include <map>
#include <sstream>

#include "ne_vision/debug/ne_rerun_debug.hpp"
#include "ne_vision/debug/ne_debug_def.hpp"
#ifdef NV_ENABLE_RERUN
#include "ne_vision/debug/ne_rerun_toolkit.hpp"
#endif
#include "ne_vision/interfaces/ne_aim_state.hpp"
#include "ne_vision/interfaces/ne_armors_3d.hpp"
#include "ne_vision/interfaces/ne_frame_input.hpp"
#include "ne_vision/interfaces/ne_gimbal_control_ref.hpp"
#include "ne_vision/interfaces/ne_robot_state.hpp"
#include "ne_vision/ne_channals.hpp"
#include "ne_vision/utils/ne_math.hpp"
#include "ne_vision/utils/ne_param.hpp"
#include "ne_vision/utils/ne_tools.hpp"
#include "ne_vision/utils/ne_code_profiler.hpp"

namespace ne_vision
{

NeRerunDebug::NeRerunDebug(const std::string& name) : name_(name),
    jpeg_quality_(std::clamp(NV_PARAM["rerun_debug"]["jpeg_quality"].as<int>(95), 0, 100))
{
  // 获取装甲板的尺寸信息
  auto armor = NV_PARAM["rm"]["armor"];
  armor_info_.small_w = armor["small"]["width"].as<double>();
  armor_info_.small_h = armor["small"]["height"].as<double>();
  armor_info_.large_w = armor["large"]["width"].as<double>();
  armor_info_.large_h = armor["large"]["height"].as<double>();
  armor_info_.outpost_w = armor["outpost"]["width"].as<double>();
  armor_info_.outpost_h = armor["outpost"]["height"].as<double>();

  // 厚度可以不配置
  armor_info_.thickness = armor["thickness"].as<double>(armor_info_.thickness);
}

void NeRerunDebug::DebugTask()
{
  bool rerun = false;
#ifdef NV_ENABLE_RERUN
  rerun = NV_RERUN_REC.IsEnabled();
#endif
  // === [AI实现] 开始 ===
  // 网页从图像历史中查找规划所用帧；Rerun 仍独立使用最新帧。
  const auto paired = web_.Collect();
  const auto frames = NV_CHANNELS.frame_input_sPtr();
  const auto newest = frames->GetNewestStamp();
  const auto web_stamp = paired ? paired : newest;
  const bool want_web = web_stamp && web_.WantsFrame(*web_stamp);
  const bool want_rerun = rerun && newest && IsNewStamp(*newest, last_frame_stamp_);
  interfaces::NeFrameInput_t msg, captured;
  const bool latest_ok = (want_rerun || (want_web && !paired)) &&
                         frames->Receive(msg) && !msg.frame.Empty();
  const bool separate = paired && (!latest_ok || msg.cap_stamp != *paired);
  const bool stream = want_web &&
      (separate ? frames->Find(captured, [&](const auto& f) {
                    return f.cap_stamp == *paired;
                  }) && !captured.frame.Empty()
                : latest_ok);
  rerun = want_rerun && latest_ok;
  if (stream || rerun)
  {
    const auto& web_frame = separate ? captured : msg;
    // === [AI实现] 结束 ===
    // 等待第一次有效图像接收到后，根据实际情况发布一次相机和图像参数
#ifdef NV_ENABLE_RERUN
    if (rerun && !run_once_flag_)
    {
      try
      {
        auto camera = NV_PARAM["hardware"]["camera"]["camera_matrix"];
        Eigen::Matrix3d K = Eigen::Matrix3d::Identity();
        K(0, 0) = camera["fx"].as<double>();
        K(1, 1) = camera["fy"].as<double>();
        K(0, 2) = camera["cx"].as<double>();
        K(1, 2) = camera["cy"].as<double>();
        if (K.cast<float>().allFinite() && K(0, 0) > 0.0 && K(1, 1) > 0.0)
        {
          NV_RERUN_REC.LogStaticPinhole(name_ + NVD_CAMERA_PARAM_P,
                                        K,
                                        msg.frame.Size().width,
                                        msg.frame.Size().height);
          run_once_flag_ = true;
        }
        else
        {
          NV_WARN("Invalid camera intrinsics for Rerun: check fx/fy/cx/cy.");
        }
      }
      catch (const YAML::Exception& e)
      {
        NV_WARN("Failed to read camera intrinsics for Rerun: {}", e.what());
      }
    }

#endif
    try
    {
      const double   web_scale = stream ? web_.Scale() : 1.0;
      if (stream)
      {
        const cv::Mat& image = web_frame.frame; // [AI实现]
        cv::Mat                    scaled;
        const cv::Mat&             src = web_scale < 0.999 ? scaled : image;
        if (web_scale < 0.999)
          cv::resize(image, scaled, cv::Size(), web_scale, web_scale, cv::INTER_LINEAR);
        std::vector<unsigned char> web_jpeg;
        if (cv::imencode(".jpg",
                         src,
                         web_jpeg,
                         {cv::IMWRITE_JPEG_QUALITY, web_.Quality()}))
        {
          web_.Frame(web_frame.cap_stamp, web_jpeg); // [AI实现]
#ifdef NV_ENABLE_RERUN
          if (rerun && !separate && web_scale >= 0.999) // [AI实现]
            NV_RERUN_REC.LogJpeg(
                name_ + NVD_CAMERA_FRAME_P, std::move(web_jpeg), msg.cap_stamp);
#endif
        }
      }
#ifdef NV_ENABLE_RERUN
      if (rerun && (!stream || separate || web_scale < 0.999)) // [AI实现]
      {
        const cv::Mat& image = msg.frame; // [AI实现]
        std::vector<unsigned char> rerun_jpeg;
        if (cv::imencode(".jpg",
                         image,
                         rerun_jpeg,
                         {cv::IMWRITE_JPEG_QUALITY, jpeg_quality_}))
        {
          NV_RERUN_REC.LogJpeg(
              name_ + NVD_CAMERA_FRAME_P, std::move(rerun_jpeg), msg.cap_stamp);
        }
      }
#endif
    }
    catch (const cv::Exception& error)
    {
      NV_WARN("JPEG encoding failed: {}", error.what());
    }
    if (rerun) last_frame_stamp_ = msg.cap_stamp; // [AI实现]
  }

#ifdef NV_ENABLE_RERUN
  if (!rerun)
    return;
  // 记录 IMU 欧拉角，沿用规划器的转换约定和弧度单位。
  interfaces::NeImuData_t imu_angles;
  if (NV_CHANNELS.imu_data_sPtr()->Receive(imu_angles) &&
      IsNewStamp(imu_angles.receive_stamp, last_imu_stamp_))
  {
    const auto quat = imu_angles.quat.normalized();
    NV_RERUN_REC.LogF64(name_ + NVD_IMU_YAW_P,
                        math::QuaternionToYaw(quat),
                        imu_angles.receive_stamp);
    NV_RERUN_REC.LogF64(name_ + NVD_IMU_PITCH_P,
                        math::QuaternionToPitch(quat),
                        imu_angles.receive_stamp);
    last_imu_stamp_ = imu_angles.receive_stamp;
  }

  // 画识别器标注
  interfaces::NeArmors2D_t armors_2d;
  if (NV_CHANNELS.armor2d_sPtr()->Receive(armors_2d) &&
      IsNewStamp(armors_2d.cap_stamp, last_armor2d_stamp_))
  {
    last_armor2d_stamp_ = armors_2d.cap_stamp;
    std::vector<std::vector<Eigen::Vector2d>> groups;
    for (const auto& armor : armors_2d.armors)
    {
      groups.emplace_back(std::vector<Eigen::Vector2d>({armor.LB, armor.RT}));
      groups.emplace_back(std::vector<Eigen::Vector2d>({armor.LT, armor.RB}));
    }

    NV_RERUN_REC.LogLines2D(name_ + NVD_CAMERA_DETECT_RESULT_P,
                            groups,
                            NV_RERUN_COLOR_GREEN,
                            2.0f,
                            armors_2d.cap_stamp);
  }

  // 画2D trakcer结果（3D，IMU系），并写tf
  interfaces::NeArmors3D_t armors_3d;
  if (NV_CHANNELS.armor3d_sPtr()->Receive(armors_3d) &&
      IsNewStamp(armors_3d.cap_stamp, last_armor3d_stamp_))
  {
    last_armor3d_stamp_ = armors_3d.cap_stamp;
    // 发布imu到相机系的TF
    NV_RERUN_REC.LogTF(name_ + NVD_IMU_P,
                       NVD_GIMBAL_N,
                       armors_3d.imu_data.quat,
                       Eigen::Vector3d(0, 0, 0),
                       armors_3d.cap_stamp);
    NV_RERUN_REC.LogTF(name_ + NVD_GIMBAL_P,
                       NVD_CAMERA_N,
                       armors_3d.gimbal_to_camera.q(),
                       armors_3d.gimbal_to_camera.t(),
                       armors_3d.cap_stamp);

    if (!armors_3d.armors.empty())
    {

      // 根据ID获取装甲板类型，设置尺寸
      auto type = GetArmorTypeFromId(armors_3d.aim_id);

      double w = armor_info_.small_w;
      double h = armor_info_.small_h;

      if (type == "large")
      {
        w = armor_info_.large_w;
        h = armor_info_.large_h;
      }
      else if (type == "outpost")
      {
        w = armor_info_.outpost_w;
        h = armor_info_.outpost_h;
      }

      std::vector<NeRerunBox> boxes;
      NeRerunBox              box;
      for (const auto& armor : armors_3d.armors)
      {

        box.position = armor.t;
        box.rotation = armor.q;

        box.length = armor_info_.thickness;
        box.width = w;
        box.height = h;

        box.color = NV_RERUN_COLOR_GREEN;

        boxes.push_back(box);
      }

      NV_RERUN_REC.LogBoxes3D(
          name_ + NVD_DETECTED_ARMOR3D_P, boxes, armors_3d.cap_stamp);
    }
  }

  // 画3D tracker结果（3D，IMU系）
  // 这里不用维护TF，由上面那个维护
  interfaces::NeAimState_t aim_state;
  const bool has_aim_state = NV_CHANNELS.aim_state_sPtr()->Receive(aim_state);
  if (has_aim_state &&
      IsNewStamp(aim_state.cap_stamp, last_aim_state_stamp_))
  {
    last_aim_state_stamp_ = aim_state.cap_stamp;
    if (aim_state.has_target && aim_state.debug.all_armors.size() >= 3)
    {
      // 绘制内容

      // 1. 绘制3D信息

      // 根据装甲板类型设置尺寸
      double w = armor_info_.small_w;
      double h = armor_info_.small_h;

      if (aim_state.armor_id == "large" || aim_state.armor_id == "1")
      {
        w = armor_info_.large_w;
        h = armor_info_.large_h;
      }
      else if (aim_state.armor_id == "outpost")
      {
        w = armor_info_.outpost_w;
        h = armor_info_.outpost_h;
      }

      // 根据装甲板ID获取PITCH角度
      double pitch = GetPitchFromId(aim_state.armor_id);

      // 使用所有装甲板数据计算伪中心
      Eigen::Vector3d center(0, 0, 0);
      for (const auto& armor : aim_state.debug.all_armors)
      {
        center += Eigen::Vector3d(armor[0], armor[1], armor[2]);
      }
      center /= static_cast<double>(aim_state.debug.all_armors.size());

      NeRerunBox              box;
      std::vector<NeRerunBox> boxes;

      // 绘制四个装甲板
      for (const auto& armor : aim_state.debug.all_armors)
      {
        box.position = Eigen::Vector3d(armor[0], armor[1], armor[2]);
        box.rotation = Eigen::AngleAxisd(armor[3], Eigen::Vector3d::UnitZ());

        box.rotation =
            box.rotation * Eigen::AngleAxisd(-pitch, Eigen::Vector3d::UnitY());

        box.length = armor_info_.thickness * 2;
        box.width = w;
        box.height = h;

        box.color = NV_RERUN_COLOR_PURPLE;

        boxes.push_back(box);
      }

      // 绘制中心
      box.position = center;
      box.rotation = Eigen::Quaterniond::Identity();
      box.length = armor_info_.thickness * 2;
      box.width = armor_info_.thickness * 2;
      box.height = armor_info_.thickness * 2;
      box.color = NV_RERUN_COLOR_RED;
      boxes.push_back(box);

      NV_RERUN_REC.LogBoxes3D(
          name_ + NVD_TRACKER_ARMOR3D_P, boxes, aim_state.cap_stamp);

      // 2. 绘制模型信息
      NV_RERUN_REC.LogF64(name_ + NVD_TRACKER3D_DIS_P,
                          aim_state.debug.model_dis,
                          aim_state.cap_stamp);
      NV_RERUN_REC.LogF64(name_ + NVD_TRACKER3D_YAW_P,
                          aim_state.debug.model_yaw,
                          aim_state.cap_stamp);
      NV_RERUN_REC.LogF64(name_ + NVD_TRACKER3D_OMEGA_P,
                          aim_state.debug.model_omega,
                          aim_state.cap_stamp);
      // 计算z1～z3
      double z1, z2, z3 = 0;
      if (aim_state.armor_id == "outpost")
      {
        z1 = aim_state.debug.all_armors[0][2];
        z2 = aim_state.debug.all_armors[1][2];
        z3 = aim_state.debug.all_armors[2][2];
      }
      else
      {
        z1 = aim_state.debug.all_armors[0][2];
        z2 = aim_state.debug.all_armors[1][2];
        z3 = 0.0;
      }
      NV_RERUN_REC.LogF64(name_ + NVD_TRACKER3D_Z1_P, z1, aim_state.cap_stamp);
      NV_RERUN_REC.LogF64(name_ + NVD_TRACKER3D_Z2_P, z2, aim_state.cap_stamp);
      NV_RERUN_REC.LogF64(name_ + NVD_TRACKER3D_Z3_P, z3, aim_state.cap_stamp);

      // 计算半径
      Eigen::Vector2d center_2d;
      center_2d << center.x(), center.y();
      double r1 = (center_2d - aim_state.debug.all_armors[0].head<2>()).norm();
      double r2 = (center_2d - aim_state.debug.all_armors[1].head<2>()).norm();
      NV_RERUN_REC.LogF64(name_ + NVD_TRACKER3D_R1_P, r1, aim_state.cap_stamp);
      NV_RERUN_REC.LogF64(name_ + NVD_TRACKER3D_R2_P, r2, aim_state.cap_stamp);
    }
    else
    {
      // 清除内容
    }
  }

  // 画规划器结果，包括：
  // 注意：上述结果最终stamp都应对齐于cap_stamp（时间戳导入control_stamp）.
  //      比如你计算ns后的预期落点只能在ns后的照片中才能体现。
  //      如果我们能够捕获到ns后的实际落点和预期落点的差异，就可以针对性的调整延迟。
  interfaces::NeGimbalControlRef_t gimbal_control_ref;
  const bool has_control_ref =
      NV_CHANNELS.gimbal_control_ref_sPtr()->Receive(gimbal_control_ref);
  const bool control_ref_updated =
      has_control_ref &&
      IsNewStamp(gimbal_control_ref.control_stamp, last_control_stamp_);
  if (control_ref_updated)
  {
    last_control_stamp_ = gimbal_control_ref.control_stamp;
    NV_RERUN_REC.LogF64(name_ + NVD_PLANNER_REF_YAW_P,
                        gimbal_control_ref.yaw_ref,
                        gimbal_control_ref.control_stamp);
    NV_RERUN_REC.LogF64(name_ + NVD_PLANNER_REF_PITCH_P,
                        gimbal_control_ref.pitch_ref,
                        gimbal_control_ref.control_stamp);

    // 偏移量相对于 ref；yaw_ref 已由规划器展开，边界保留同一分支。
    // 不单独 WrapToPi，否则跨零/±pi 时上下边界可能分居曲线两端。
    // 无效参考的范围可能未初始化，用 NaN 标记该时刻无有效边界。
    const double invalid_bound = std::numeric_limits<double>::quiet_NaN();
    const auto& range = gimbal_control_ref.reachable_range;
    NV_RERUN_REC.LogF64(name_ + NVD_PLANNER_FIRE_YAW_MIN_P,
                        gimbal_control_ref.valid
                            ? gimbal_control_ref.yaw_ref - range.yaw_right_offset
                            : invalid_bound,
                        gimbal_control_ref.control_stamp);
    NV_RERUN_REC.LogF64(name_ + NVD_PLANNER_FIRE_YAW_MAX_P,
                        gimbal_control_ref.valid
                            ? gimbal_control_ref.yaw_ref + range.yaw_left_offset
                            : invalid_bound,
                        gimbal_control_ref.control_stamp);
    NV_RERUN_REC.LogF64(name_ + NVD_PLANNER_FIRE_PITCH_MIN_P,
                        gimbal_control_ref.valid
                            ? gimbal_control_ref.pitch_ref - range.pitch_down_offset
                            : invalid_bound,
                        gimbal_control_ref.control_stamp);
    NV_RERUN_REC.LogF64(name_ + NVD_PLANNER_FIRE_PITCH_MAX_P,
                        gimbal_control_ref.valid
                            ? gimbal_control_ref.pitch_ref + range.pitch_up_offset
                            : invalid_bound,
                        gimbal_control_ref.control_stamp);
    NV_RERUN_REC.LogF64(name_ + NVD_PLANNER_REF_YAW_V_P,
                        gimbal_control_ref.yaw_v_ref,
                        gimbal_control_ref.control_stamp);
    NV_RERUN_REC.LogF64(name_ + NVD_PLANNER_REF_PITCH_V_P,
                        gimbal_control_ref.pitch_v_ref,
                        gimbal_control_ref.control_stamp);

    NV_RERUN_REC.LogF64(name_ + NVD_PLANNER_DES_YAW_P,
                        gimbal_control_ref.debug_info.yaw_des,
                        gimbal_control_ref.control_stamp);
    NV_RERUN_REC.LogF64(name_ + NVD_PLANNER_DES_PITCH_P,
                        gimbal_control_ref.debug_info.pitch_des,
                        gimbal_control_ref.control_stamp);
  }

  // 画时间信息，包括每次的运算时间和运算频率，以及云台等其他信息
  // GPT完成
  interfaces::NeImuData_t                     imu_data;
  NeChannelData_t<interfaces::NeRobotState_t> robot_state_raw;
  bool                                        is_received_ok = true;
  is_received_ok &= NV_CHANNELS.imu_data_sPtr()->Receive(imu_data);
  is_received_ok &= NV_CHANNELS.robot_state_sPtr()->ReceiveRaw(robot_state_raw);
  if (is_received_ok &&
      (IsNewStamp(imu_data.receive_stamp, last_status_imu_stamp_) ||
       IsNewStamp(robot_state_raw.header.stamp, last_status_robot_stamp_) ||
       control_ref_updated))
  {
    last_status_imu_stamp_ = imu_data.receive_stamp;
    last_status_robot_stamp_ = robot_state_raw.header.stamp;
    const auto&     robot_state = robot_state_raw.data;
    const char*     color = robot_state.our_color == 'R'   ? "Red"
                            : robot_state.our_color == 'B' ? "Blue"
                                                           : "Unknown";
    const double    yaw = math::QuaternionToYaw(imu_data.quat);
    const double    pitch = math::QuaternionToPitch(imu_data.quat);
    const bool      valid_rates = std::abs(std::cos(pitch)) > 1e-6;
    Eigen::Vector3d rates = Eigen::Vector3d::Zero();
    if (valid_rates)
      rates =
          math::BodyAngularVelocityToEulerRates(imu_data.quat, imu_data.gyro);

    const auto number = [](double value, int precision) {
      if (!std::isfinite(value))
        return std::string("—");
      std::ostringstream out;
      out.imbue(std::locale::classic());
      out << std::fixed << std::setprecision(precision) << value;
      return out.str();
    };
    const auto frequency = [&](double interval) {
      return interval > 0.0 ? number(1.0 / interval, 1) : std::string("—");
    };

    // 排序后输出，避免模块行随注册顺序发生变化。
    std::map<std::string, NeCodeProfiler::ResultData_t> profiles;
    NeCodeProfiler::ForEach(
        [&](const std::string& name, NeCodeProfiler& profiler) {
          profiles.emplace(name, profiler.GetResult());
        });

    const bool has_target = has_aim_state && aim_state.has_target &&
                            !aim_state.debug.all_armors.empty();
    // 使用最近检测中同编号装甲板的实际颜色；无匹配或颜色冲突时不猜测。
    const char* target_color = "—";
    interfaces::NeArmors2D_t target_detections;
    if (has_target && NV_CHANNELS.armor2d_sPtr()->Receive(target_detections))
    {
      char matched_color = 0;
      for (const auto& armor : target_detections.armors)
      {
        if (armor.armor_id != aim_state.armor_id)
          continue;
        if (matched_color != 0 && matched_color != armor.armor_color)
        {
          matched_color = 'N';
          break;
        }
        matched_color = armor.armor_color;
      }
      if (matched_color == 'R')
        target_color = "Red";
      else if (matched_color == 'B')
        target_color = "Blue";
    }

    std::ostringstream markdown;
    markdown << "### State\n\n"
             << "| Name | Value |\n"
             << "|:--|:--|\n"
             << "| Color | " << color << " |\n"
             << "| Bullet speed (m/s) | "
             << number(robot_state.bullet_speed, 1) << " |\n"
             << "\n### Target\n\n"
             << "| Name | Value |\n"
             << "|:--|:--|\n"
             << "| Armor ID | " << (has_target ? aim_state.armor_id : "NULL")
             << " |\n"
             << "| Color | " << target_color << " |\n"
             << "| Angular velocity (rad/s) | "
             << (has_target ? number(aim_state.debug.model_omega, 3) : "—")
             << " |\n"
             << "| Distance (m) | "
             << (has_target ? number(aim_state.debug.model_dis, 3) : "—")
             << " |\n\n"
             << "### Gimbal\n\n"
             << "| Axis | Position (rad) | Velocity (rad/s) |\n"
             << "|:--|--:|--:|\n"
             << "| Yaw | " << number(yaw, 3) << " | "
             << (valid_rates ? number(rates.z(), 3) : "—") << " |\n"
             << "| Pitch | " << number(pitch, 3) << " | "
             << (valid_rates ? number(rates.y(), 3) : "—") << " |\n\n"
             << "### Performance\n\n"
             << "| Module | Time (ms) | Avg time (ms) | Rate (Hz) | Avg rate "
                "(Hz) |\n"
             << "|:--|--:|--:|--:|--:|\n";
    for (const auto& [module, result] : profiles)
    {
      std::string label;
      for (char c : module)
      {
        if (c == '|')
          label += "\\|";
        else if (c == '\n' || c == '\r')
          label += ' ';
        else
          label += c;
      }
      markdown << "| " << label << " | "
               << number(result.GetLastDurationS() * 1000.0, 3) << " | "
               << number(result.GetAvgDurationS() * 1000.0, 3) << " | "
               << frequency(result.GetLastIntervalS()) << " | "
               << frequency(result.GetAvgIntervalS()) << " |\n";
    }
    markdown
        << "\nAverages: ~1 s window. Rate = 1 / interval. — = unavailable.\n";
    NV_RERUN_REC.LogMarkdown(name_ + NVD_DEBUG_P + "/status",
                             markdown.str(),
                             imu_data.receive_stamp);
  }
#endif
}

} // namespace ne_vision
