// 在没有相机、串口或推理后端的情况下验证真实 C++ 调试任务。
#include <Eigen/Dense>
#include "ne_vision/debug/ne_rerun_debug.hpp"
#include "ne_vision/ne_channals.hpp"
#include "ne_vision/utils/ne_param.hpp"
#include <thread>
using namespace ne_vision;
using namespace std::chrono_literals;

int main(int argc, char** argv)
{
  if (argc != 2 || !NV_PARAM.LoadFromFile(argv[1]))
    return 1;
  NeRerunDebug task("probe");
  if (!task.StartWeb())
    return 2;
  for (int i = 0; i < 125; i++)
  {
    const auto                 t = std::chrono::steady_clock::now();
    interfaces::NeFrameInput_t frame;
    frame.frame = cv::Mat(240, 320, CV_8UC3, cv::Scalar(30, 20, 10));
    frame.cap_stamp = t;
    NV_CHANNELS.frame_input_sPtr()->Transmit(frame, t);
    interfaces::NeImuData_t imu{};
    imu.receive_stamp = t - 1ms;
    imu.quat.setIdentity();
    imu.gyro.setZero();
    imu.acc.setZero();
    NV_CHANNELS.imu_data_sPtr()->Transmit(imu, imu.receive_stamp);
    interfaces::NeGimbalControlRef_t control{};
    control.cap_stamp = t;
    control.control_stamp = t + 5ms;
    control.debug_info.impact_point = Eigen::Vector3d(2., .1, -.2); // [AI实现]
    NV_CHANNELS.gimbal_control_ref_sPtr()->Transmit(control,
                                                    control.control_stamp);
    interfaces::NeArmors2D_t obs{};
    obs.cap_stamp = t;
    obs.our_color = 'B';
    obs.armors.emplace_back("1", 'R', 10, 5, 10, 12, 20, 5, 20, 12);
    NV_CHANNELS.armor2d_sPtr()->Transmit(obs, t);
    // === [AI实现] 开始 ===
    interfaces::NeAimState_t aim{};
    aim.cap_stamp = t;
    aim.has_target = true;
    aim.has_cap_imu = true;
    aim.cap_imu_data = imu;
    aim.cap_imu_data.receive_stamp = t;
    aim.cap_imu_data.big_to_small.t().x() = .1;
    aim.armor_id = "1";
    aim.debug.all_armors.emplace_back(2., 0., 0., 0.);
    aim.debug.imm_phase = 1;
    aim.debug.imm_mu0 = 0.5;
    aim.debug.imm_mu1 = aim.debug.imm_mu2 = 0.25;
    aim.debug.model_nis = 7.5;
    aim.debug.motion_cov_std = 0.012;
    NV_CHANNELS.aim_state_sPtr()->Transmit(aim, t);
    // === [AI实现] 结束 ===
    // === [AI实现] 开始 ===
    // 故意让最新图像与跟踪状态比规划结果快一帧。
    frame.cap_stamp = aim.cap_stamp = t + 1ms;
    NV_CHANNELS.frame_input_sPtr()->Transmit(frame, frame.cap_stamp);
    NV_CHANNELS.aim_state_sPtr()->Transmit(aim, aim.cap_stamp);
    // === [AI实现] 结束 ===
    task.DebugTask();
    std::this_thread::sleep_for(20ms);
  }
  task.StopWeb();
}
