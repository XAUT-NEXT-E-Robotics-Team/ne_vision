// 海康相机驱动（MVS SDK）

#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <stop_token>
#include <string>
#include <thread>

#include <opencv2/core/mat.hpp>
#include "ne_vision/utils/ne_device_clock_mapper.hpp" // [AI实现]

namespace ne_vision{
namespace drivers{

// 相机输出的像素格式
// AUTO = 不修改相机当前的像素格式，由 onFrame 按实际收到的格式处理。
enum class NeHikPixelFormat_e
{
  AUTO,
  MONO8,
  BAYER_RG8,
  BAYER_BG8,
  BAYER_GB8,
  BAYER_GR8,
  RGB8,
  BGR8,
};

enum class NeHikImageOrientation_e
{
  NORMAL,      // 正装
  ROTATE_180,  // 倒装，最终画面旋转 180°
};

struct NeHikDriverParams_t
{
  std::string serial_number = "";     // 空 = 使用枚举到的第一台相机
  float       exposure_us   = 5000.0f; // 曝光时间，单位微秒
  float       gain_db       = 0.0f;    // 增益，单位 dB
  bool        auto_exposure = false;
  bool        auto_gain     = false;
  NeHikImageOrientation_e image_orientation =
      NeHikImageOrientation_e::NORMAL;

  // 分辨率：0 = 不修改，保持相机默认值
  int width  = 0;
  int height = 0;

  NeHikPixelFormat_e pixel_format = NeHikPixelFormat_e::AUTO;

  int watchdog_ms       = 500; // 看门狗判定掉线的时长
  int retry_interval_ms = 500; // 打开/重连失败后隔多久再试
};

class NeHikDriver
{
public:
  using FrameCallback_t =
      std::function<void(cv::Mat& frame, std::chrono::steady_clock::time_point stamp)>;

  NeHikDriver(const std::string& camera_name,
              FrameCallback_t    callback,
              const NeHikDriverParams_t& params = {});
  ~NeHikDriver();

  // 不允许拷贝：内部持有设备句柄，拷贝会导致双重释放
  NeHikDriver(const NeHikDriver&)            = delete;
  NeHikDriver& operator=(const NeHikDriver&) = delete;


  void Open();//打开相机


  void Stop();//关闭相机

  bool IsOpen() const;

  inline std::string GetCameraName() const { return name_; }
  inline std::string GetName() const { return "ne_hik_driver"; }

  // 累计收到的帧数
  uint64_t frame_count() const;

  void onFrame(void* frame_out);

  int64_t ms_since_last_frame() const;


  // 是否收到过 SDK 的"设备断开"通知。
  bool device_lost() const;

  // 由 SDK 的异常回调转发
  void onDeviceLost();


  //断线重连
  bool ReconnectDevice(std::stop_token st = {});


private:

  bool openDevice();

  // 配置相机端翻转，并计算主机需补翻的方向。
  void configureImageOrientation();

  // 只释放设备句柄，不做 SDK 全局反初始化
  void closeHandle(bool stop_grabbing = true);

  std::string   name_;
  NeHikDriverParams_t  cfg_;
  FrameCallback_t callback_;

  void* handle_ = nullptr;

  std::atomic<bool> is_open_{false};

  //记录是否初始化
  bool sdk_ready_ = false;

  // 置 true 让正在重试的 ReconnectDevice 尽快退出
  std::atomic<bool> stop_requested_{false};

  std::atomic<uint64_t> frame_count_{0};
  // === [AI实现] 开始 ===
  NeDeviceClockMapper clock_mapper_;
  uint64_t tick_freq_hz_ = 0;
  std::atomic<double> exposure_us_{cfg_.exposure_us};
  // === [AI实现] 结束 ===
  // 最近一帧到达的时间
  std::atomic<int64_t> last_frame_ns_{0};

  std::atomic<bool> device_lost_{false};

  // 主机端需要补翻的方向。2 = 不需要软件翻转。
  std::atomic<int> software_flip_code_{2};
  cv::Mat          software_flip_buffer_;

  void watchdogLoop(std::stop_token st);

  //看门狗
  std::jthread watchdog_thread_;
};

} // namespace drivers
} // namespace ne_vision
