#pragma once
#include <chrono>
#include <cstdint>
#include <memory>
#include <vector>
#include <optional> // [AI实现]

namespace ne_vision
{
enum class WebType : uint16_t
{
  Session = 1,
  Image,
  Armors2D,
  Armors3D,
  Aim,
  Control,
  Imu,
  Robot,
  Profiler,
  Log
};
class NeWebDebug
{
public:
  using Stamp = std::chrono::steady_clock::time_point;
  NeWebDebug();
  ~NeWebDebug();
  bool Start();
  void Stop();
  std::optional<Stamp> Collect(); // [AI实现] 返回调试图像应选取的拍摄时间
  bool   WantsFrame(Stamp stamp) const;
  int    Quality() const;
  double Scale() const;
  void   Frame(Stamp stamp, const std::vector<unsigned char>& jpeg);

private:
  struct Sender;
  std::unique_ptr<Sender> sender_;
};
} // namespace ne_vision
