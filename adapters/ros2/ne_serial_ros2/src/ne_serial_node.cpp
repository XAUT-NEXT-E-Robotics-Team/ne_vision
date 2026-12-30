#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>

#include <geometry_msgs/msg/twist.hpp>
#include <ne_vision_interfaces/msg/autoaim_to_down.hpp>
#include <ne_vision_interfaces/msg/down_to_autoaim.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "ne_serial_driver/ne_serial_driver.hpp"
#include "ne_serial_ros2/serial_protocols.hpp"

namespace ne_serial_ros2
{
using namespace std::chrono_literals;
using namespace ne_vision_interfaces::msg;
using ne_vision::drivers::BaudRate_e;
using ne_vision::drivers::NeSerialDriver;
using Twist = geometry_msgs::msg::Twist;
using Clock = std::chrono::steady_clock;

template <typename T>
class Latest
{
public:
  void Store(const T& value)
  {
    std::lock_guard lock(mutex_);
    value_ = value;
    stamp_ = Clock::now();
  }

  T Read(std::chrono::milliseconds timeout)
  {
    std::lock_guard lock(mutex_);
    if (stamp_ == Clock::time_point{} || Clock::now() - stamp_ >= timeout)
      return T{};
    return value_;
  }

private:
  std::mutex        mutex_;
  T                 value_{};
  Clock::time_point stamp_{};
};

struct TxSettings
{
  Clock::duration           period;
  std::chrono::milliseconds timeout;
};

template <typename Send>
std::jthread StartSender(TxSettings settings, Send send)
{
  return std::jthread([settings, send](std::stop_token stop) {
    auto next = Clock::now();
    while (!stop.stop_requested())
    {
      send(settings.timeout);
      next += settings.period;
      // 过载后跳过错过的周期，避免追赶式连发。低频时分段等待便于退出。
      if (next < Clock::now())
        next = Clock::now() + settings.period;
      while (!stop.stop_requested() && Clock::now() < next)
        std::this_thread::sleep_until(std::min(next, Clock::now() + 10ms));
    }
  });
}

class NeSerialNode final : public rclcpp::Node
{
public:
  explicit NeSerialNode(const rclcpp::NodeOptions& options)
      : Node("ne_serial_ros2", options)
  {
    const auto port =
        declare_parameter<std::string>("serial_port", "/dev/ttyTHS1");
    const int  baud = declare_parameter<int>("baud_rate", 921600);
    const bool sim = declare_parameter("use_sim_serial", false);
    const bool nav = declare_parameter("enable_nav_protocol", false);
    const bool twist = declare_parameter("enable_twist_bridge", false);
    const auto aim_settings = settings("autoaim", 200.0, 200);
    const auto nav_settings = settings("nav", 100.0, 250);
    const auto qos = rclcpp::QoS(1);
    aim_pub_ =
        create_publisher<DownToAutoaim>("/ne_vision/down_to_autoaim", qos);
    aim_sub_ = create_subscription<AutoaimToDown>(
        "/ne_vision/autoaim_to_down",
        qos,
        [this](AutoaimToDown::ConstSharedPtr msg) { aim_.Store(*msg); });
    nav_sub_ = create_subscription<NavToDown>(
        "/ne_vision/nav_to_down", qos, [this](NavToDown::ConstSharedPtr msg) {
          nav_.Store(*msg);
        });
    if (twist)
      twist_sub_ = create_subscription<Twist>(
          "/cmd_vel_mpc", qos, [this](Twist::ConstSharedPtr msg) {
            NavToDown cmd;
            cmd.vx = msg->linear.x;
            cmd.vy = msg->linear.y;
            cmd.wz = msg->angular.z;
            nav_.Store(cmd);
          });

    if (sim)
    {
      sim_timer_ = create_wall_timer(10ms, [this]() {
        GimbalInputProtocol_t data{};
        data.q[0] = 1.0f;
        data.our_color = 'R';
        data.bullet_speed = 20.0f;
        receiveAim(data);
      });
      RCLCPP_INFO(get_logger(), "Simulated serial enabled, no device opened");
      return;
    }
    if (port.empty() || (baud != 9600 && baud != 57600 && baud != 115200 &&
                         baud != 230400 && baud != 460800 && baud != 921600))
      throw std::invalid_argument("Invalid serial port or baud rate");

    driver_ =
        std::make_unique<NeSerialDriver>(port, static_cast<BaudRate_e>(baud));
    driver_->NewProtocolHandler<GimbalInputProtocol_t>(autoaim_rx_cmd)
        ->AddCallBack([this](const auto& data) { receiveAim(data); });
    if (nav)
    {
      nav_pub_ = create_publisher<DownToNav>("/ne_vision/down_to_nav", qos);
      driver_->NewProtocolHandler<NavRxProtocol_t>(nav_rx_cmd, -1)
          ->AddCallBack([this](const auto& data) {
            auto msg = std::make_unique<DownToNav>(UnpackNavRx(data));
            msg->header.stamp = now();
            if (rclcpp::ok(get_node_base_interface()->get_context()))
              nav_pub_->publish(std::move(msg));
          });
      RCLCPP_INFO(get_logger(),
                  "Navigation protocol enabled (TX cmd=0x04 active, RX "
                  "cmd=0x03 placeholder)");
    }
    driver_->Open();
    aim_tx_ = StartSender(aim_settings, [this](auto timeout) {
      if (driver_->IsOpen())
        driver_->TransmitProtocol(autoaim_tx_cmd, packAim(aim_.Read(timeout)));
    });
    if (nav)
      nav_tx_ = StartSender(nav_settings, [this](auto timeout) {
        if (driver_->IsOpen())
          sendNav(nav_.Read(timeout));
      });
    RCLCPP_INFO(get_logger(),
                "Serial driver started on %s at %d baud",
                port.c_str(),
                baud);
  }

  ~NeSerialNode() override
  {
    if (!driver_)
      return;
    aim_tx_.request_stop();
    nav_tx_.request_stop();
    if (aim_tx_.joinable())
      aim_tx_.join();
    if (nav_tx_.joinable())
    {
      nav_tx_.join();
      if (driver_->IsOpen())
        sendNav(NavToDown{});
    }
    driver_->Stop();
  }

private:
  TxSettings
  settings(const std::string& prefix, double default_hz, int default_ms)
  {
    const auto hz = declare_parameter(prefix + "_tx_hz", default_hz);
    const auto ms =
        declare_parameter<int>(prefix + "_tx_timeout_ms", default_ms);
    if (!std::isfinite(hz) || hz < 0.001 || hz > 1e6 || ms < 0)
      throw std::invalid_argument("Invalid TX rate or timeout for " + prefix);
    return {std::chrono::duration_cast<Clock::duration>(
                std::chrono::duration<double>(1.0 / hz)),
            std::chrono::milliseconds(ms)};
  }

  void receiveAim(const GimbalInputProtocol_t& data)
  {
    auto  msg = std::make_unique<DownToAutoaim>();
    auto& q = msg->orientation;
    q.w = data.q[0];
    q.x = data.q[1];
    q.y = data.q[2];
    q.z = data.q[3];
    auto& g = msg->angular_velocity;
    g.x = data.gyro[0];
    g.y = data.gyro[1];
    g.z = data.gyro[2];
    auto& a = msg->linear_acceleration;
    a.x = data.acc[0];
    a.y = data.acc[1];
    a.z = data.acc[2];
    msg->our_color = data.our_color;
    msg->bullet_speed = data.bullet_speed;
    msg->big_to_small_yaw = data.big_to_small_yaw;

    const double norm =
        std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    const bool quat = std::isfinite(norm) && norm > 1e-6;
    const bool gyro =
        std::isfinite(g.x) && std::isfinite(g.y) && std::isfinite(g.z);
    const bool acc =
        std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z);
    const bool yaw = std::isfinite(data.big_to_small_yaw);
    const bool color = data.our_color == 'R' || data.our_color == 'B';
    const bool speed = std::isfinite(data.bullet_speed) &&
                       data.bullet_speed >= 0 && data.bullet_speed <= 30;
    if (!quat || !gyro || !acc || !yaw || !color || !speed)
    {
      RCLCPP_WARN_THROTTLE(get_logger(),
                           *get_clock(),
                           1000,
                           "Rejected frame (valid quaternion=%d gyro=%d acc=%d "
                           "big_to_small_yaw=%d color=%d speed=%d)",
                           quat,
                           gyro,
                           acc,
                           yaw,
                           color,
                           speed);
      return;
    }
    // 保留串口原始分量，归一化由使用 IMU 的节点完成。
    msg->header.stamp = now();
    if (rclcpp::ok(get_node_base_interface()->get_context()))
      aim_pub_->publish(std::move(msg));
  }

  static GimbalControlProtocol_t packAim(const AutoaimToDown& cmd)
  {
    if (cmd.state < AutoaimToDown::STATE_WARNING ||
        cmd.state > AutoaimToDown::STATE_AIMING)
      return {};
    const uint8_t state =
        cmd.state == AutoaimToDown::STATE_AIMING ? 0x03 : 0x01;
    return {state,
            cmd.yaw,
            cmd.pitch,
            cmd.yaw_v,
            cmd.pitch_v,
            cmd.yaw_left_offset,
            cmd.yaw_right_offset,
            cmd.pitch_up_offset,
            cmd.pitch_down_offset};
  }

  void sendNav(NavToDown cmd)
  {
    if (!std::isfinite(cmd.vx) || !std::isfinite(cmd.vy) ||
        !std::isfinite(cmd.wz))
    {
      cmd.vx = cmd.vy = cmd.wz = 0;
      cmd.mode = 0;
    }
    driver_->TransmitProtocol(nav_tx_cmd, PackNavTx(cmd));
  }

  Latest<AutoaimToDown>                          aim_;
  Latest<NavToDown>                              nav_;
  rclcpp::Publisher<DownToAutoaim>::SharedPtr    aim_pub_;
  rclcpp::Publisher<DownToNav>::SharedPtr        nav_pub_;
  rclcpp::Subscription<AutoaimToDown>::SharedPtr aim_sub_;
  rclcpp::Subscription<NavToDown>::SharedPtr     nav_sub_;
  rclcpp::Subscription<Twist>::SharedPtr         twist_sub_;
  rclcpp::TimerBase::SharedPtr                   sim_timer_;
  std::unique_ptr<NeSerialDriver>                driver_;
  std::jthread                                   aim_tx_, nav_tx_;
};
} // namespace ne_serial_ros2

RCLCPP_COMPONENTS_REGISTER_NODE(ne_serial_ros2::NeSerialNode)
