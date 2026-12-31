// 海康相机驱动实现

#include "ne_hik_driver/ne_hik_driver.hpp"

#include <atomic>
#include <chrono>
#include <cstring>
#include <cmath> // [AI实现]
#include <stop_token>
#include <thread>

#include <MvCameraControl.h>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "ne_vision/utils/ne_log.hpp"

namespace ne_vision{
namespace drivers{

static int64_t now_ns()//读取当前时刻
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

static void hikImageCallback(MV_FRAME_OUT* frame, void* user, bool bAutoFree)
{
  (void)bAutoFree;

  if (user == nullptr)
    return;

  static_cast<NeHikDriver*>(user)->onFrame(frame);
}

static void hikExceptionCallback(unsigned int nMsgType, void* user)//异常事件回调转发
{
  if (user == nullptr)
    return;

  if (nMsgType == MV_EXCEPTION_DEV_DISCONNECT)
    static_cast<NeHikDriver*>(user)->onDeviceLost();
}

//构造函数，存名字，回调与参数
NeHikDriver::NeHikDriver(const std::string& camera_name,
                         FrameCallback_t    callback,
                         const NeHikDriverParams_t& params)
    : name_(camera_name), cfg_(params), callback_(std::move(callback))
{
}

NeHikDriver::~NeHikDriver()
{
  Stop();
}

// 图像方向处理 

namespace detail
{

// 返回补翻代码：2=不翻，-1=XY，1=X，0=Y。
int ComputeSoftwareFlipCode(bool rotate_180,
                            bool hardware_reverse_x,
                            bool hardware_reverse_y)
{
  const bool need_reverse_x = rotate_180 != hardware_reverse_x;
  const bool need_reverse_y = rotate_180 != hardware_reverse_y;

  if (!need_reverse_x && !need_reverse_y)
    return 2;
  if (need_reverse_x && need_reverse_y)
    return -1;
  return need_reverse_x ? 1 : 0;
}

// 按代码补翻；无需处理时直接返回原帧，避免复制。
cv::Mat* ApplySoftwareFlip(cv::Mat& frame,
                           int      flip_code,
                           cv::Mat& flip_buffer)
{
  if (flip_code == 2)
    return &frame;

  cv::flip(frame, flip_buffer, flip_code);
  return &flip_buffer;
}

} // namespace detail

// 设置相机布尔节点，并读回实际值。
static bool setBoolAndReadBack(void*       handle,
                               const char* key,
                               bool        desired,
                               bool&       actual)
{
  actual = false;
  const int set_ret = MV_CC_SetBoolValue(handle, key, desired);

  bool      readback = false;
  const int get_ret  = MV_CC_GetBoolValue(handle, key, &readback);
  if (get_ret == MV_OK)
    actual = readback;
  else if (set_ret == MV_OK)
    actual = desired;

  return set_ret == MV_OK && actual == desired;
}

void NeHikDriver::configureImageOrientation()
{
  const bool rotate_180 =
      cfg_.image_orientation == NeHikImageOrientation_e::ROTATE_180;

  bool actual_x = false;
  bool actual_y = false;
  const bool configured_x =
      setBoolAndReadBack(handle_, "ReverseX", rotate_180, actual_x);
  const bool configured_y =
      setBoolAndReadBack(handle_, "ReverseY", rotate_180, actual_y);

  const int software_flip_code = detail::ComputeSoftwareFlipCode(
      rotate_180, actual_x, actual_y);
  software_flip_code_.store(software_flip_code, std::memory_order_release);

  const char* hardware_flip =
      actual_x && actual_y ? "X+Y" : actual_x ? "X" : actual_y ? "Y" : "无";
  const char* software_flip =
      software_flip_code == 2   ? "无"
      : software_flip_code == -1 ? "X+Y"
      : software_flip_code == 1  ? "X"
                                 : "Y";

  if (rotate_180 && (!configured_x || !configured_y))
  {
    NV_WARN("[{}] 方向未完全硬件生效：硬件={} 软件={}",
            name_,
            hardware_flip,
            software_flip);
  }
  else
  {
    NV_INFO("[{}] 方向={} 硬件={} 软件={}",
            name_,
            rotate_180 ? "倒装" : "正装",
            hardware_flip,
            software_flip);
  }
}



void NeHikDriver::Open()//打开看门狗线程
{
  if (watchdog_thread_.joinable())
  {
    return;
  }
  stop_requested_.store(false,std::memory_order_release);

  watchdog_thread_ =
        std::jthread([this](std::stop_token st) { watchdogLoop(st); });
  
}

bool NeHikDriver::openDevice()//打开相机（含初始化）
{
  if (handle_ != nullptr)
    return true;
  if (!sdk_ready_)
  {
    if (MV_CC_Initialize() != MV_OK)
      return false;
    sdk_ready_ = true;
  }
  MV_CC_DEVICE_INFO_LIST list;
  memset(&list, 0, sizeof(list));
  //枚举查找设备
  int ret = MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &list);
  if (ret != MV_OK || list.nDeviceNum == 0)
    return false;

  // 选定相机
  int idx = 0;
  if (!cfg_.serial_number.empty())
  {
    idx = -1;
    for (unsigned int i = 0; i < list.nDeviceNum; ++i)
    {
      const MV_CC_DEVICE_INFO* info = list.pDeviceInfo[i];
      const char* sn = nullptr;

      if (info->nTLayerType == MV_GIGE_DEVICE)
        sn = (const char*)info->SpecialInfo.stGigEInfo.chSerialNumber;
      else if (info->nTLayerType == MV_USB_DEVICE)
        sn = (const char*)info->SpecialInfo.stUsb3VInfo.chSerialNumber;

      if (sn != nullptr && cfg_.serial_number == sn)
      {
        idx = (int)i;
        break;
      }
    }
    if (idx < 0)
      return false;
  }
//创建相机句柄
  ret = MV_CC_CreateHandle(&handle_, list.pDeviceInfo[idx]);
  if (ret != MV_OK)
  {
    handle_ = nullptr;
    return false;
  }
//打开相机
  ret = MV_CC_OpenDevice(handle_);
  if (ret != MV_OK)
  {
    closeHandle(false);
    return false;
  }

  // 关触发，连续采集
  MV_CC_SetEnumValue(handle_, "TriggerMode", MV_TRIGGER_MODE_OFF);

  // 曝光
  if (cfg_.auto_exposure)
  {
    MV_CC_SetEnumValue(
        handle_, "ExposureAuto", MV_EXPOSURE_AUTO_MODE_CONTINUOUS);
  }
  else
  {
    MV_CC_SetEnumValue(handle_, "ExposureAuto", MV_EXPOSURE_AUTO_MODE_OFF);
    MV_CC_SetFloatValue(handle_, "ExposureTime", cfg_.exposure_us);
  }

  // 增益
  if (cfg_.auto_gain)
  {
    MV_CC_SetEnumValue(handle_, "GainAuto", MV_GAIN_MODE_CONTINUOUS);
  }
  else
  {
    MV_CC_SetEnumValue(handle_, "GainAuto", MV_GAIN_MODE_OFF);
    MV_CC_SetFloatValue(handle_, "Gain", cfg_.gain_db);
  }

  // 像素格式：AUTO 表示不动相机当前的设置
  switch (cfg_.pixel_format)
  {
  case NeHikPixelFormat_e::MONO8:
    MV_CC_SetEnumValue(handle_, "PixelFormat", PixelType_Gvsp_Mono8);
    break;
  case NeHikPixelFormat_e::BAYER_RG8:
    MV_CC_SetEnumValue(handle_, "PixelFormat", PixelType_Gvsp_BayerRG8);
    break;
  case NeHikPixelFormat_e::BAYER_BG8:
    MV_CC_SetEnumValue(handle_, "PixelFormat", PixelType_Gvsp_BayerBG8);
    break;
  case NeHikPixelFormat_e::BAYER_GB8:
    MV_CC_SetEnumValue(handle_, "PixelFormat", PixelType_Gvsp_BayerGB8);
    break;
  case NeHikPixelFormat_e::BAYER_GR8:
    MV_CC_SetEnumValue(handle_, "PixelFormat", PixelType_Gvsp_BayerGR8);
    break;
  case NeHikPixelFormat_e::RGB8:
    MV_CC_SetEnumValue(handle_, "PixelFormat", PixelType_Gvsp_RGB8_Packed);
    break;
  case NeHikPixelFormat_e::BGR8:
    MV_CC_SetEnumValue(handle_, "PixelFormat", PixelType_Gvsp_BGR8_Packed);
    break;
  case NeHikPixelFormat_e::AUTO:
    break;
  }

  // 分辨率：0 表示不动相机当前的设置
  if (cfg_.width > 0)
    MV_CC_SetIntValueEx(handle_, "Width", cfg_.width);
  if (cfg_.height > 0)
    MV_CC_SetIntValueEx(handle_, "Height", cfg_.height);

  configureImageOrientation();

// 注册异常回调：设备断开时 SDK 会调用它
  MV_CC_RegisterExceptionCallBack(handle_, hikExceptionCallback, this);

  // 注册回调；回调返回自行回收
  ret = MV_CC_RegisterImageCallBackEx2(handle_, hikImageCallback, this, true);
  if (ret != MV_OK)
  {
    closeHandle();
    return false;
  }

  // === [AI实现] 开始 ===
  // 每次开流重新查询。设备未公开频率时不猜测 USB 时间戳单位。
  clock_mapper_.Reset();
  tick_freq_hz_ = 0;
  for (const char* key : {"GevTimestampTickFrequency", "TimestampTickFrequency"})
  {
    MVCC_INTVALUE_EX freq{};
    if (MV_CC_GetIntValueEx(handle_, key, &freq) == MV_OK && freq.nCurValue > 0)
    {
      tick_freq_hz_ = static_cast<uint64_t>(freq.nCurValue);
      break;
    }
  }
  if (!tick_freq_hz_)
    NV_WARN("Camera timestamp frequency unavailable, using host arrival time");
  else
    NV_INFO("Camera timestamp frequency: {} Hz", tick_freq_hz_);
  // === [AI实现] 结束 ===
  ret = MV_CC_StartGrabbing(handle_);//开流
  if (ret != MV_OK)
  {
    closeHandle();
    return false;
  }
  // 计时从"开流成功"这一刻算起。
  last_frame_ns_.store(now_ns(), std::memory_order_release);
  device_lost_.store(false, std::memory_order_release);
  is_open_.store(true, std::memory_order_release);

  return true;
}

void NeHikDriver::closeHandle(bool stop_grabbing)
{
  if (handle_ == nullptr)
    return;

  // 相机已经掉线时，StopGrabbing 可能失败甚至阻塞，所以允许跳过
  if (stop_grabbing)
    MV_CC_StopGrabbing(handle_);

  MV_CC_CloseDevice(handle_);
  MV_CC_DestroyHandle(handle_);
  handle_ = nullptr;
  is_open_.store(false, std::memory_order_release);
}
void NeHikDriver::Stop()//关闭相机
{
  // 发停止信号
  stop_requested_.store(true, std::memory_order_release);

  watchdog_thread_.request_stop();//停止看门狗线程
  if (watchdog_thread_.joinable())
    watchdog_thread_.join();



  closeHandle();

  // SDK 全局反初始化只在这里做一次
  if (sdk_ready_)
  {
    MV_CC_Finalize();
    sdk_ready_ = false;
  }
}

bool NeHikDriver::IsOpen() const
{
  return is_open_.load(std::memory_order_acquire);
}

uint64_t NeHikDriver::frame_count() const
{
  return frame_count_.load(std::memory_order_relaxed);
}



void NeHikDriver::onFrame(void* frame_out)//包装与翻译图像
{
  const auto entry_stamp = std::chrono::steady_clock::now(); // [AI实现]
  auto* frame = static_cast<MV_FRAME_OUT*>(frame_out);

  if (frame == nullptr || frame->pBufAddr == nullptr)
    return;

  const MV_FRAME_OUT_INFO_EX* info = &frame->stFrameInfo;
  if (info->nFrameLen == 0)
    return;
  // === [AI实现] 开始 ===
  // 看门狗只记录到达时刻，曝光中点只用于后续图像与姿态同步。
  last_frame_ns_.store(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          entry_stamp.time_since_epoch()).count(),
      std::memory_order_release);
  const uint64_t tick = (uint64_t(info->nDevTimeStampHigh) << 32) |
                        info->nDevTimeStampLow;
  const auto synced_stamp = clock_mapper_.Map(tick, tick_freq_hz_, entry_stamp);
  const double exp_us =
      std::isfinite(info->fExposureTime) && info->fExposureTime > 0
          ? info->fExposureTime : exposure_us_.load(std::memory_order_relaxed);
  auto cap_stamp = synced_stamp;
  // 过滤无法转换为主机时钟时长的异常元数据。
  constexpr auto max_us = std::chrono::duration_cast<std::chrono::microseconds>(
      std::chrono::steady_clock::duration::max()).count();
  if (std::isfinite(exp_us) && exp_us > 0 && exp_us <= static_cast<double>(max_us))
    cap_stamp -= std::chrono::microseconds(std::llround(0.5 * exp_us));
  // === [AI实现] 结束 ===

  frame_count_.fetch_add(1, std::memory_order_relaxed);

  // 用 nExtendWidth/Height：它们是 32 位，比 16 位的 nWidth/nHeight 安全
  const int w = (int)info->nExtendWidth;
  const int h = (int)info->nExtendHeight;

  // 按相机实际输出的像素格式准备要交出去的图。
  // converted 存转换结果，frame_mat 是最终交给回调的那张。
  cv::Mat converted;
  cv::Mat frame_mat;

  switch (info->enPixelType)
  {
  case PixelType_Gvsp_Mono8:
    frame_mat = cv::Mat(h, w, CV_8UC1, frame->pBufAddr);   // 零拷贝
    break;

  case PixelType_Gvsp_BGR8_Packed:                         // 相机直出就是 BGR
    frame_mat = cv::Mat(h, w, CV_8UC3, frame->pBufAddr);
    break;

  case PixelType_Gvsp_RGB8_Packed:
  {
    cv::Mat raw(h, w, CV_8UC3, frame->pBufAddr);
    cv::cvtColor(raw, converted, cv::COLOR_RGB2BGR);
    frame_mat = converted;
    break;
  }

  case PixelType_Gvsp_BayerRG8:
  case PixelType_Gvsp_BayerBG8:
  case PixelType_Gvsp_BayerGB8:
  case PixelType_Gvsp_BayerGR8:
  {
    cv::Mat   raw(h, w, CV_8UC1, frame->pBufAddr);
    const int code = info->enPixelType == PixelType_Gvsp_BayerRG8 ? cv::COLOR_BayerRG2BGR
                   : info->enPixelType == PixelType_Gvsp_BayerBG8 ? cv::COLOR_BayerBG2BGR
                   : info->enPixelType == PixelType_Gvsp_BayerGB8 ? cv::COLOR_BayerGB2BGR
                                                                   : cv::COLOR_BayerGR2BGR;
    cv::cvtColor(raw, converted, code);
    frame_mat = converted;
    break;
  }

  default:
    //其他格式原样传出
    frame_mat = cv::Mat(h, w, CV_8UC1, frame->pBufAddr);
    break;
  }

  cv::Mat* output = detail::ApplySoftwareFlip(
      frame_mat,
      software_flip_code_.load(std::memory_order_acquire),
      software_flip_buffer_);
  callback_(*output, cap_stamp); // [AI实现]

  // 回调返回后，frame_mat 析构，但它没有拥有数据，所以不会释放 SDK 的内存
}



int64_t NeHikDriver::ms_since_last_frame() const//多久未出图
{
  const int64_t last = last_frame_ns_.load(std::memory_order_acquire);

  
  if (last == 0)
    return -1;

  return (now_ns() - last) / 1000000; // 纳秒 -> 毫秒
}




bool NeHikDriver::device_lost() const//设备是否断联
{
  return device_lost_.load(std::memory_order_acquire);
}

void NeHikDriver::onDeviceLost()//断联后操作
{

  device_lost_.store(true, std::memory_order_release);
  is_open_.store(false, std::memory_order_release);
}


bool NeHikDriver::ReconnectDevice(std::stop_token st)// 断线重连实现
{

  closeHandle(false);
  stop_requested_.store(false, std::memory_order_release);

  const int retry_ms = cfg_.retry_interval_ms > 50 ? cfg_.retry_interval_ms : 500;

  while (!stop_requested_.load(std::memory_order_acquire) &&
         !st.stop_requested())
  {
    if (openDevice())
      return true;

    for (int slept = 0; slept < retry_ms; slept += 50)   // 分片睡眠，阻塞尝试重连
    {
      if (stop_requested_.load(std::memory_order_acquire) ||
          st.stop_requested())
        return false;
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  }
  return false;
}

//看门狗的实现
void NeHikDriver::watchdogLoop(std::stop_token st)
{
  const int tick_ms  = cfg_.watchdog_ms > 40 ? cfg_.watchdog_ms / 2 : 20;
  const int retry_ms = cfg_.retry_interval_ms > 50 ? cfg_.retry_interval_ms : 500;

  while(!st.stop_requested() && !openDevice()){
    NV_WARN("[{}] 打开失败，{} ms 后重试...", name_, retry_ms);

    std::this_thread::sleep_for(std::chrono::milliseconds(retry_ms));

  }
  if(st.stop_requested()) return;

  NV_INFO("[{}] 相机已打开", name_);

  while (!st.stop_requested())
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(tick_ms));

    if (st.stop_requested())
      break;

    const int64_t gap     = ms_since_last_frame();
    const bool    offline = device_lost() || gap > cfg_.watchdog_ms;//定义离线条件
    if (!offline)
      continue;

    NV_WARN("[{}] 检测到掉线（断开标志={}，没出图 {} ms），开始重连...",
            name_,
            (int)device_lost(),
            (long long)gap);

    // 阻塞
    if (!ReconnectDevice(st))
      break;

    NV_INFO("[{}] 重连成功", name_);
  }
}

} // namespace drivers
} // namespace ne_vision
