#include <atomic>
#include <cmath>
#include <filesystem>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <ne_vision_interfaces/msg/autoaim_to_down.hpp>
#include <ne_vision_interfaces/msg/autoaim_to_nav.hpp>
#include <ne_vision_interfaces/msg/down_to_autoaim.hpp>
#include <ne_vision_interfaces/msg/nav_to_autoaim.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <yaml-cpp/yaml.h>

#include "ne_hik_driver/ne_hik_driver.hpp"
#include "ne_vision/ne_auto_aim.hpp"

namespace ne_vision_ros2
{
using namespace ne_vision_interfaces::msg;
using namespace ne_vision::drivers;
using ne_vision::NeAutoAimResult_t;

namespace
{
rclcpp::NodeOptions makeNodeOptions(const rclcpp::NodeOptions& options)
{
  // 自动声明外部 YAML / 启动参数传入的所有嵌套参数，支持纯 ROS 2 参数体系。
  rclcpp::NodeOptions opts = options;
  opts.automatically_declare_parameters_from_overrides(true);
  return opts;
}

std::string stripTrailingSlash(std::string path)
{
  while (path.size() > 1 && path.back() == '/')
    path.pop_back();
  return path;
}

std::string expandShareDir(std::string value, const std::string& share_dir)
{
  if (share_dir.empty())
    return value;
  constexpr std::string_view macro = "<SHARE_DIR>";
  std::size_t                pos = 0;
  while ((pos = value.find(macro, pos)) != std::string::npos)
  {
    value.replace(pos, macro.size(), share_dir);
    pos += share_dir.size();
  }
  return value;
}

YAML::Node parameterToYaml(const rclcpp::Parameter& param,
                           const std::string&       share_dir)
{
  switch (param.get_type())
  {
  case rclcpp::ParameterType::PARAMETER_BOOL: return YAML::Node(param.as_bool());
  case rclcpp::ParameterType::PARAMETER_INTEGER:
    return YAML::Node(param.as_int());
  case rclcpp::ParameterType::PARAMETER_DOUBLE:
    return YAML::Node(param.as_double());
  case rclcpp::ParameterType::PARAMETER_STRING:
    return YAML::Node(expandShareDir(param.as_string(), share_dir));
  case rclcpp::ParameterType::PARAMETER_BOOL_ARRAY:
  {
    YAML::Node seq(YAML::NodeType::Sequence);
    for (bool v : param.as_bool_array())
      seq.push_back(v);
    return seq;
  }
  case rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY:
  {
    YAML::Node seq(YAML::NodeType::Sequence);
    for (int64_t v : param.as_integer_array())
      seq.push_back(v);
    return seq;
  }
  case rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY:
  {
    YAML::Node seq(YAML::NodeType::Sequence);
    for (double v : param.as_double_array())
      seq.push_back(v);
    return seq;
  }
  case rclcpp::ParameterType::PARAMETER_STRING_ARRAY:
  {
    YAML::Node seq(YAML::NodeType::Sequence);
    for (const auto& v : param.as_string_array())
      seq.push_back(expandShareDir(v, share_dir));
    return seq;
  }
  default: return YAML::Node();
  }
}

void insertDottedPath(YAML::Node&        root,
                      const std::string& dotted_key,
                      const YAML::Node&  value)
{
  // yaml-cpp 必须用 reset() 移动句柄，避免 operator= 直接覆盖父节点内容。
  YAML::Node  cur = root;
  std::size_t start = 0;
  while (true)
  {
    const std::size_t dot = dotted_key.find('.', start);
    if (dot == std::string::npos)
    {
      cur[dotted_key.substr(start)] = value;
      break;
    }
    const std::string segment = dotted_key.substr(start, dot - start);
    if (!cur[segment].IsMap())
      cur[segment] = YAML::Node(YAML::NodeType::Map);
    cur.reset(cur[segment]);
    start = dot + 1;
  }
}
} // namespace

class NeVisionNode final : public rclcpp::Node
{
public:
  explicit NeVisionNode(const rclcpp::NodeOptions& options)
      : Node("ne_vision_ros2", makeNodeOptions(options)),
        enable_camera_(getOrDeclareParam<bool>("enable_camera", true)),
        hik_driver_(
            "camera",
            // === [AI实现] 开始 ===
            [this](cv::Mat& frame, auto stamp) {
              auto_aim_.UpdateFrame(frame, "hik_camera", stamp);
            },
            // === [AI实现] 结束 ===
            cameraParams())
  {
    const std::filesystem::path package =
        ament_index_cpp::get_package_share_directory("ne_vision_ros2");
    std::string share_dir = getOrDeclareParam<std::string>("share_dir", "");
    if (share_dir.empty())
      share_dir = package.parent_path().string();
    share_dir = stripTrailingSlash(std::move(share_dir));

    const YAML::Node config = buildAutoAimYaml(share_dir);

    const auto qos = rclcpp::QoS(1);
    down_pub_ =
        create_publisher<AutoaimToDown>("/ne_vision/autoaim_to_down", qos);
    nav_pub_ = create_publisher<AutoaimToNav>("/ne_vision/autoaim_to_nav", qos);
    down_sub_ = create_subscription<DownToAutoaim>(
        "/ne_vision/down_to_autoaim",
        qos,
        [this](DownToAutoaim::ConstSharedPtr msg) { receive(*msg); });
    nav_sub_ = create_subscription<NavToAutoaim>(
        "/ne_vision/nav_to_autoaim",
        qos,
        [this](NavToAutoaim::ConstSharedPtr msg) {
          mode_.store(msg->mode);
          enabled_.store(msg->enable_autoaim);
        });
    auto_aim_.SetGimbalCallback(
        [this](const NeAutoAimResult_t& result) { publish(result); });
    auto_aim_.Start(config);
    if (!auto_aim_.IsRunning())
      throw std::runtime_error("NeAutoAim failed to start");
    if (enable_camera_)
      hik_driver_.Open();
    RCLCPP_INFO(get_logger(),
                "Auto-aim started via pure ROS 2 parameters, share=%s camera=%s",
                share_dir.c_str(),
                enable_camera_ ? "on" : "off");
  }

  ~NeVisionNode() override
  {
    hik_driver_.Stop();
    down_sub_.reset();
    nav_sub_.reset();
    auto_aim_.Stop();
    down_pub_.reset();
    nav_pub_.reset();
  }

private:
  template <typename T>
  T getOrDeclareParam(const std::string& name, const T& default_value)
  {
    if (has_parameter(name))
    {
      T value{};
      if (get_parameter(name, value))
        return value;
      throw std::runtime_error("Parameter '" + name + "' has unexpected type");
    }
    return declare_parameter<T>(name, default_value);
  }

  double getOrDeclareDouble(const std::string& name, double default_value)
  {
    if (has_parameter(name))
    {
      const auto param = get_parameter(name);
      if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE)
        return param.as_double();
      if (param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
        return static_cast<double>(param.as_int());
      throw std::runtime_error("Parameter '" + name + "' must be numeric");
    }
    return declare_parameter<double>(name, default_value);
  }

  YAML::Node buildAutoAimYaml(const std::string& share_dir)
  {
    const std::vector<std::string> prefixes = {
        "auto_aim", "rerun_debug", "web_debug", "hardware", "rm"};
    const auto listed = list_parameters(prefixes, 0);
    YAML::Node root(YAML::NodeType::Map);
    for (const auto& name : listed.names)
    {
      const auto param = get_parameter(name);
      insertDottedPath(root, name, parameterToYaml(param, share_dir));
    }

    if (!root["auto_aim"].IsMap() || !root["hardware"].IsMap() ||
        !root["rm"].IsMap())
    {
      RCLCPP_ERROR(
          get_logger(),
          "Missing required ROS 2 parameter sections (auto_aim/hardware/rm). "
          "Load vision_ros2.yaml via --params-file or ne_vision_bringup.");
      throw std::runtime_error("Missing required auto-aim ROS 2 parameters");
    }
    if (!root["rerun_debug"].IsMap())
    {
      root["rerun_debug"] = YAML::Node(YAML::NodeType::Map);
      root["rerun_debug"]["enable"] = false;
    }
    return root;
  }

  NeHikDriverParams_t cameraParams()
  {
    NeHikDriverParams_t params;
    params.serial_number =
        getOrDeclareParam<std::string>("hik_camera.serial_number", "");
    params.width = static_cast<int>(getOrDeclareParam<int64_t>("hik_camera.width", 1440));
    params.height = static_cast<int>(getOrDeclareParam<int64_t>("hik_camera.height", 1080));
    params.exposure_us =
        static_cast<float>(getOrDeclareDouble("hik_camera.exposure_us", 8000.0));
    params.gain_db =
        static_cast<float>(getOrDeclareDouble("hik_camera.gain_db", 10.0));
    params.watchdog_ms =
        static_cast<int>(getOrDeclareParam<int64_t>("hik_camera.watchdog_ms", 500));
    params.retry_interval_ms = static_cast<int>(
        getOrDeclareParam<int64_t>("hik_camera.retry_interval_ms", 500));

    const std::string format =
        getOrDeclareParam<std::string>("hik_camera.pixel_format", "BGR8");
    static const std::map<std::string, NeHikPixelFormat_e> kPixelFormats = {
        {"AUTO", NeHikPixelFormat_e::AUTO},
        {"MONO8", NeHikPixelFormat_e::MONO8},
        {"BAYER_RG8", NeHikPixelFormat_e::BAYER_RG8},
        {"BAYER_BG8", NeHikPixelFormat_e::BAYER_BG8},
        {"BAYER_GB8", NeHikPixelFormat_e::BAYER_GB8},
        {"BAYER_GR8", NeHikPixelFormat_e::BAYER_GR8},
        {"RGB8", NeHikPixelFormat_e::RGB8},
        {"BGR8", NeHikPixelFormat_e::BGR8},
    };
    const auto it = kPixelFormats.find(format);
    if (it == kPixelFormats.end())
    {
      RCLCPP_ERROR(get_logger(), "Unsupported hik_camera.pixel_format: %s", format.c_str());
      throw std::runtime_error("Unsupported hik_camera.pixel_format");
    }
    params.pixel_format = it->second;
    params.image_orientation = getOrDeclareParam<bool>("hik_camera.rotate_180", true)
                                   ? NeHikImageOrientation_e::ROTATE_180
                                   : NeHikImageOrientation_e::NORMAL;
    return params;
  }

  void receive(const DownToAutoaim& msg)
  {
    const auto&              a = msg.linear_acceleration;
    const auto&              g = msg.angular_velocity;
    const auto&              q = msg.orientation;
    const Eigen::Vector3d    acc(a.x, a.y, a.z), gyro(g.x, g.y, g.z);
    const Eigen::Quaterniond quat(q.w, q.x, q.y, q.z);
    const double             norm = quat.norm();
    if (!acc.allFinite() || !gyro.allFinite() || !std::isfinite(norm) ||
        norm <= 1e-6 || !std::isfinite(msg.big_to_small_yaw) ||
        (msg.our_color != DownToAutoaim::COLOR_RED &&
         msg.our_color != DownToAutoaim::COLOR_BLUE) ||
        !std::isfinite(msg.bullet_speed) || msg.bullet_speed < 0 ||
        msg.bullet_speed > 30)
    {
      RCLCPP_WARN_THROTTLE(get_logger(),
                           *get_clock(),
                           1000,
                           "Rejected invalid IMU or robot state");
      return;
    }
    auto_aim_.UpdateRobotInfo(msg.our_color, msg.bullet_speed);
    auto_aim_.UpdateImu(acc, gyro, quat.normalized(), msg.big_to_small_yaw);
    // 无相机时同步器没有图像输入。仅随有效下位机反馈报告空闲，不生成检测结果。
    if (!enable_camera_)
      publish(NeAutoAimResult_t{});
  }

  void publish(const NeAutoAimResult_t& result)
  {
    if (!rclcpp::ok(get_node_base_interface()->get_context()))
      return;
    auto down = std::make_unique<AutoaimToDown>();
    auto nav = std::make_unique<AutoaimToNav>();
    down->header.stamp = now();
    down->state = AutoaimToDown::STATE_IDLE;
    if (enabled_.load())
    {
      down->state = static_cast<uint8_t>(result.state);
      down->yaw = result.control_ref.yaw;
      down->pitch = result.control_ref.pitch;
      down->yaw_v = result.control_ref.yaw_v;
      down->pitch_v = result.control_ref.pitch_v;
      down->yaw_left_offset = result.reachable_range.yaw_left_offset;
      down->yaw_right_offset = result.reachable_range.yaw_right_offset;
      down->pitch_up_offset = result.reachable_range.pitch_up_offset;
      down->pitch_down_offset = result.reachable_range.pitch_down_offset;
    }
    nav->header = down->header;
    nav->state = down->state;
    nav->has_target = down->state == AutoaimToDown::STATE_AIMING;
    // 核心暂未提供目标 ID 和距离，角度使用云台参考角。
    nav->target_yaw = down->yaw;
    nav->target_pitch = down->pitch;
    down_pub_->publish(std::move(down));
    nav_pub_->publish(std::move(nav));
  }

  const bool                                     enable_camera_;
  std::atomic<bool>                              enabled_{true};
  std::atomic<uint8_t>                           mode_{0};
  rclcpp::Publisher<AutoaimToDown>::SharedPtr    down_pub_;
  rclcpp::Publisher<AutoaimToNav>::SharedPtr     nav_pub_;
  rclcpp::Subscription<DownToAutoaim>::SharedPtr down_sub_;
  rclcpp::Subscription<NavToAutoaim>::SharedPtr  nav_sub_;
  ne_vision::NeAutoAim                           auto_aim_;
  NeHikDriver                                    hik_driver_;
};
} // namespace ne_vision_ros2

RCLCPP_COMPONENTS_REGISTER_NODE(ne_vision_ros2::NeVisionNode)
