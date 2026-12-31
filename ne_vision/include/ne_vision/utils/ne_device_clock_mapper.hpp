// === [AI实现] 开始 ===
#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>

namespace ne_vision
{
// 单路设备时钟映射。由同一采集线程顺序调用，无法消除固定传输延迟。
class NeDeviceClockMapper
{
public:
  using TimePoint = std::chrono::steady_clock::time_point;

  // [AI实现] 用最近的最小到达偏移消除单向传输抖动。
  TimePoint Map(uint64_t dev_tick, uint64_t tick_freq_hz, TimePoint host_now)
  {
    if (!dev_tick || !tick_freq_hz)
    {
      Reset();
      return host_now;
    }

    if (freq_ != tick_freq_hz || dev_tick == last_tick_ || host_now < host_)
      return anchor(dev_tick, tick_freq_hz, host_now);

    // 无符号差值自然处理 64 位回绕。短计数器仅在跨越边界时接受回绕。
    uint64_t delta = dev_tick - last_tick_;
    if (dev_tick < last_tick_)
    {
      if (last_tick_ > 0xc0000000ULL && last_tick_ <= UINT32_MAX &&
          dev_tick < 0x40000000ULL)
        delta = static_cast<uint32_t>(delta);
      else if (last_tick_ < (UINT64_MAX / 4) * 3 || dev_tick > UINT64_MAX / 4)
        return anchor(dev_tick, tick_freq_hz, host_now);
    }

    // 只积分帧间差，避免大计数值转浮点丢失精度。先检查旧包络，
    // 再纳入当前帧，防止设备时间突然前跳被新的最小值掩盖。
    const double elapsed = std::chrono::duration<double>(host_now - host_).count();
    offset_ += elapsed - static_cast<double>(delta) / freq_;
    if (std::abs(offset_ - minimum_) > 0.050)
      return anchor(dev_tick, tick_freq_hz, host_now);

    last_tick_ = dev_tick;
    host_ = host_now;
    offsets_[next_] = offset_;
    next_ = (next_ + 1) % offsets_.size();
    count_ = std::min(count_ + 1, offsets_.size());
    minimum_ = *std::min_element(offsets_.begin(), offsets_.begin() + count_);
    return host_now - std::chrono::duration_cast<TimePoint::duration>(
                          std::chrono::duration<double>(offset_ - minimum_));
  }

  // [AI实现] 下帧重新建立基准。
  void Reset()
  {
    freq_ = 0;
    minimum_ = offset_ = 0;
    count_ = next_ = 0;
  }

  // [AI实现] 主机到达时刻与映射结果的差值。
  double LastJitterMs() const { return 1000.0 * (offset_ - minimum_); }

private:
  // [AI实现] 异常帧本身只返回主机时间，后续最小值可继续下降。
  TimePoint anchor(uint64_t tick, uint64_t freq, TimePoint now)
  {
    Reset();
    last_tick_ = tick;
    freq_ = freq;
    host_ = now;
    offsets_[0] = 0;
    count_ = next_ = 1;
    return now;
  }

  std::array<double, 120> offsets_{};
  std::size_t count_ = 0, next_ = 0;
  uint64_t last_tick_ = 0, freq_ = 0;
  TimePoint host_{};
  double offset_ = 0, minimum_ = 0;
};
} // namespace ne_vision
// === [AI实现] 结束 ===
