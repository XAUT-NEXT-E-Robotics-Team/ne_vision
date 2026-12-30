#pragma once

#include <cstdint>
#include <type_traits>
#include <ne_vision_interfaces/msg/down_to_nav.hpp>
#include <ne_vision_interfaces/msg/nav_to_down.hpp>

namespace ne_serial_ros2
{
constexpr uint8_t autoaim_rx_cmd = 0x01;
constexpr uint8_t autoaim_tx_cmd = 0x02;
constexpr uint8_t nav_rx_cmd = 0x03;
constexpr uint8_t nav_tx_cmd = 0x04;

// 与 reality 保持同一字节序和字段顺序。包头、命令和 CRC 由驱动处理。
#pragma pack(push, 1)
struct GimbalInputProtocol_t
{
  float q[4]; // w, x, y, z
  float gyro[3];
  float acc[3];
  float big_to_small_yaw; // 大小YAW变换关系：仅哨兵
  char  our_color;
  float bullet_speed;
};

struct GimbalControlProtocol_t
{
  uint8_t state;
  float   yaw, pitch, yaw_v, pitch_v;
  float   yaw_left_offset, yaw_right_offset, pitch_up_offset, pitch_down_offset;
};

// 导航接收协议（当前暂未定义字段，仅 1 字节占位）。
struct NavRxProtocol_t
{
  // 目前没用仅占位
  uint8_t reserved{0};
};

// 导航发送协议（上位机 → 下位机底盘速度指令）。
struct NavTxProtocol_t
{
  // 注意线速度单位是 m/s，角速度单位是 rad/s，底盘必须按此单位执行，否则会影响
  // MPC 追踪
  float   cmd_vx{0.0f};
  float   cmd_vy{0.0f};
  float   cmd_wz{0.0f};
  uint8_t chassis_mode{0}; // 预留，暂未定义具体模式
};
#pragma pack(pop)
static_assert(sizeof(GimbalInputProtocol_t) == 49);
static_assert(sizeof(GimbalControlProtocol_t) == 33);
static_assert(sizeof(NavRxProtocol_t) == 1 &&
              std::is_trivially_copyable_v<NavRxProtocol_t>);
static_assert(sizeof(NavTxProtocol_t) == 13 &&
              std::is_trivially_copyable_v<NavTxProtocol_t>);

inline ne_vision_interfaces::msg::DownToNav UnpackNavRx(const NavRxProtocol_t&)
{
  // 接收协议目前仅占位，后续确定字段后再补齐解包与 valid 标记。
  return ne_vision_interfaces::msg::DownToNav{};
}

inline NavTxProtocol_t
PackNavTx(const ne_vision_interfaces::msg::NavToDown& cmd)
{
  // 直接映射 vx、vy、wz 和 mode，不做坐标系变换（由电控完成）。
  // 调用前已处理超时和非有限值，零速输入对应 {0.0f, 0.0f, 0.0f, 0}。
  return NavTxProtocol_t{cmd.vx, cmd.vy, cmd.wz, cmd.mode};
}
} // namespace ne_serial_ros2
