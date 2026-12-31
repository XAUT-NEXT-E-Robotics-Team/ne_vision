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
    NV_CHANNELS.gimbal_control_ref_sPtr()->Transmit(control,
                                                    control.control_stamp);
    interfaces::NeArmors2D_t obs{};
    obs.cap_stamp = t;
    obs.our_color = 'B';
    obs.armors.emplace_back("1", 'R', 10, 5, 10, 12, 20, 5, 20, 12);
    NV_CHANNELS.armor2d_sPtr()->Transmit(obs, t);
    task.DebugTask();
    std::this_thread::sleep_for(20ms);
  }
  task.StopWeb();
}
