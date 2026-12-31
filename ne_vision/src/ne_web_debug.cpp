#include "ne_vision/debug/ne_web_debug.hpp"
#include "ne_vision/ne_channals.hpp"
#include "ne_vision/utils/ne_param.hpp"
#include "ne_vision/utils/ne_code_profiler.hpp"
#include "ne_vision/utils/ne_log.hpp"
#include "ne_vision/utils/ne_math.hpp"
#include <nlohmann/json.hpp>
#include <sys/socket.h>
#include <sys/un.h>
#include <poll.h>
#include <fcntl.h>
#include <unistd.h>
#include <thread>
#include <condition_variable>
#include <deque>
#include <atomic>
#include <map>
#include <optional>
#include <cstring>

namespace ne_vision
{
namespace
{
using Json = nlohmann::json;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
using T = WebType;
uint64_t ns(Clock::time_point s)
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             s.time_since_epoch())
      .count();
}
uint64_t wall()
{
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}
Json quat(const Eigen::Quaterniond& q) { return {q.w(), q.x(), q.y(), q.z()}; }
template <class V>
Json vec(const V& x)
{ return std::vector<double>(x.data(), x.data() + x.size()); }
std::string
packet(T type, Clock::time_point stamp, std::string_view body, uint64_t ms = 0)
{
  std::string out = "NVDB";
  auto        put = [&](uint64_t v, int len) {
    while (len--)
    {
      out.push_back(static_cast<char>(v & 255));
      v >>= 8;
    }
  };
  put(1, 2);
  put(static_cast<uint16_t>(type), 2);
  put(ns(stamp), 8);
  put(ms, 8);
  put(body.size(), 4);
  out.append(body);
  return out;
}
Json metadata()
{
  auto camera = NV_PARAM["hardware"]["camera"];
  auto k = camera["camera_matrix"], d = camera["dist_coeffs"],
       r = camera["gimbal_to_camera"]["r"], t = camera["gimbal_to_camera"]["t"];
  // 与 NeTracker2D 的光学坐标轴约定一致。
  Eigen::Matrix3d axis;
  axis << 0, 0, 1, -1, 0, 0, 0, -1, 0;
  Eigen::Quaterniond q = Eigen::AngleAxisd(math::DegToRad(r["y"].as<double>()),
                                           Eigen::Vector3d::UnitZ()) *
                         Eigen::AngleAxisd(math::DegToRad(r["p"].as<double>()),
                                           Eigen::Vector3d::UnitY()) *
                         Eigen::AngleAxisd(math::DegToRad(r["r"].as<double>()),
                                           Eigen::Vector3d::UnitX()) *
                         Eigen::Quaterniond(axis);
  Json               m = {
      {"adapter", NV_PARAM["web_debug"]["name"].as<std::string>("ne_vision")},
      {"image_scale",
       std::clamp(NV_PARAM["web_debug"]["image_scale"].as<double>(0.5), 0.1, 1.0)},
      {"session_id",
       std::to_string(getpid()) + "-" + std::to_string(ns(Clock::now()))},
      {"camera_matrix",
       {k["fx"].as<double>(),
        k["fy"].as<double>(),
        k["cx"].as<double>(),
        k["cy"].as<double>()}},
      {"dist_coeffs",
       {d["k1"].as<double>(),
        d["k2"].as<double>(),
        d["p1"].as<double>(),
        d["p2"].as<double>(),
        d["k3"].as<double>()}},
      {"gimbal_to_camera",
       {{"q", quat(q)},
        {"t",
         {t["x"].as<double>(), t["y"].as<double>(), t["z"].as<double>()}}}}};
  for (auto type : {"small", "large", "outpost"})
  {
    auto a = NV_PARAM["rm"]["armor"][type];
    m["dims"][type] = {a["width"].as<double>(), a["height"].as<double>()};
  }
  return m;
}
} // namespace
struct NeWebDebug::Sender
{
  std::string path = NV_PARAM["web_debug"]["socket_path"].as<std::string>(
      "/tmp/ne_vision_debug.sock");
  int quality =
      std::clamp(NV_PARAM["web_debug"]["jpeg_quality"].as<int>(35), 0, 100);
  double scale =
      std::clamp(NV_PARAM["web_debug"]["image_scale"].as<double>(0.5), 0.1, 1.0);
  double interval =
      1. / std::clamp(NV_PARAM["web_debug"]["max_fps"].as<double>(30), 1., 60.);
  Json                       meta = metadata();
  std::map<T, Stamp>         last;
  std::mutex                 mutex;
  std::condition_variable    ready;
  std::deque<std::string>    queue;
  std::optional<std::string> pending_image;
  std::atomic<bool>          quit = false, connected = false, reset = false;
  std::thread                worker;
  ~Sender()
  {
    quit = true;
    ready.notify_one();
    if (worker.joinable())
      worker.join();
  }
  // 图像采用单槽覆盖，确保慢连接永远只发送最新帧、不积压延迟。
  void pushImage(std::string data)
  {
    std::lock_guard lock(mutex);
    pending_image = std::move(data);
    ready.notify_one();
  }
  // 发送线程在锁外执行全部套接字操作，慢连接只会丢弃旧调试包。
  void push(std::string data)
  {
    std::lock_guard lock(mutex);
    if (queue.size() >= 48)
      queue.pop_front();
    queue.push_back(std::move(data));
    ready.notify_one();
  }
  bool fresh(T t, Stamp stamp)
  {
    if (last.count(t) && last[t] >= stamp)
      return false;
    last[t] = stamp;
    return true;
  }
  void emit(T t, Stamp stamp, const Json& data)
  {
    push(packet(
        t, stamp, data.dump(-1, ' ', false, Json::error_handler_t::replace)));
  }
  bool sendAll(int fd, std::string_view data)
  {
    while (!quit && !data.empty())
    {
      pollfd p{fd, POLLOUT, 0};
      if (poll(&p, 1, 150) <= 0 || !(p.revents & POLLOUT))
        return false;
#ifdef MSG_NOSIGNAL
      auto n = send(fd, data.data(), data.size(), MSG_NOSIGNAL);
#else
      auto n = send(fd, data.data(), data.size(), 0);
#endif
      if (n < 0 && (errno == EAGAIN || errno == EINTR))
        continue;
      if (n <= 0)
        return false;
      data.remove_prefix(n);
    }
    return data.empty();
  }
  void run()
  {
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    if (path.size() >= sizeof(addr.sun_path))
      return;
    std::memcpy(addr.sun_path, path.c_str(), path.size() + 1);
    while (!quit)
    {
      int fd = socket(AF_UNIX, SOCK_STREAM, 0);
      if (fd >= 0)
      {
#ifdef SO_NOSIGPIPE
        int one = 1;
        setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif
        fcntl(fd, F_SETFL, O_NONBLOCK);
        if (connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0)
        {
          {
            std::lock_guard lock(mutex);
            queue.clear();
            pending_image.reset();
          }
          reset = true;
          connected = true;
          Stamp next{};
          while (!quit)
          {
            if (Clock::now() >= next)
            {
              auto stamp = Clock::now();
              auto ms = wall();
              if (!sendAll(fd, packet(T::Session, stamp, meta.dump(), ms)))
                break;
              next = stamp + 3s;
            }
            std::unique_lock lock(mutex);
            ready.wait_until(lock, next, [&] {
              return quit || pending_image.has_value() || !queue.empty();
            });
            std::string data;
            if (pending_image.has_value())
            {
              data = std::move(*pending_image);
              pending_image.reset();
            }
            else if (!queue.empty())
            {
              data = std::move(queue.front());
              queue.pop_front();
            }
            else
            {
              continue;
            }
            lock.unlock();
            if (!sendAll(fd, data))
              break;
          }
          connected = false;
        }
        close(fd);
      }
      std::unique_lock lock(mutex);
      ready.wait_for(lock, 500ms, [&] { return quit.load(); });
    }
  }
};
NeWebDebug::NeWebDebug() = default;
NeWebDebug::~NeWebDebug() = default;
bool NeWebDebug::Start()
{
  if (!NV_PARAM["web_debug"]["enable"].as<bool>(false))
    return false;
  try
  {
    sender_ = std::make_unique<Sender>();
    if (sender_->path.size() >= sizeof(sockaddr_un::sun_path))
      throw std::invalid_argument("Socket path too long");
    sender_->worker = std::thread(&Sender::run, sender_.get());
  }
  catch (const std::exception& error)
  {
    NV_WARN("Cannot start web debugger: {}", error.what());
    sender_.reset();
    return false;
  }
  return true;
}
void NeWebDebug::Stop() { sender_.reset(); }
int    NeWebDebug::Quality() const { return sender_->quality; }
double NeWebDebug::Scale() const { return sender_->scale; }
bool   NeWebDebug::WantsFrame(Stamp stamp) const
{
  if (!sender_ || !sender_->connected)
    return false;
  auto& last = sender_->last;
  return !last.count(T::Image) ||
         std::chrono::duration<double>(stamp - last[T::Image]).count() >=
             sender_->interval;
}
void NeWebDebug::Frame(Stamp stamp, const std::vector<unsigned char>& jpeg)
{
  sender_->last[T::Image] = stamp;
  sender_->pushImage(
      packet(T::Image,
             stamp,
             {reinterpret_cast<const char*>(jpeg.data()), jpeg.size()}));
}
// === [AI实现] 开始 ===
std::optional<NeWebDebug::Stamp> NeWebDebug::Collect()
{
  if (!sender_ || !sender_->connected)
    return std::nullopt;
  // === [AI实现] 结束 ===
  auto& s = *sender_;
  if (s.reset.exchange(false))
    s.last.clear();
  using namespace interfaces;
  // === [AI实现] 开始 ===
  // 同一次读取固定规划快照。相机、跟踪和规划各自异步，禁止拼接相邻帧。
  NeGimbalControlRef_t p;
  NeAimState_t c;
  const bool control = NV_CHANNELS.gimbal_control_ref_sPtr()->Receive(p);
  const auto same_frame = [&](const auto& msg) {
    return msg.cap_stamp == p.cap_stamp;
  };
  const auto latest = NV_CHANNELS.frame_input_sPtr()->GetNewestStamp();
  const bool paired = control && latest && *latest >= p.cap_stamp &&
                      *latest - p.cap_stamp <= 200ms &&
                      NV_CHANNELS.aim_state_sPtr()->Find(c, same_frame);
  const bool have_aim = paired || NV_CHANNELS.aim_state_sPtr()->Receive(c);
  const auto read = [&](const auto& channel, auto& msg) {
    return paired ? channel->Find(msg, same_frame) : channel->Receive(msg);
  };
  NeArmors2D_t a;
  if (read(NV_CHANNELS.armor2d_sPtr(), a) && s.fresh(T::Armors2D, a.cap_stamp))
  // === [AI实现] 结束 ===
  {
    Json list = Json::array();
    for (auto& x : a.armors)
      list.push_back({{"LT", vec(x.LT)},
                      {"LB", vec(x.LB)},
                      {"RT", vec(x.RT)},
                      {"RB", vec(x.RB)},
                      {"center", vec(x.center)},
                      {"armor_id", x.armor_id},
                      {"armor_color", std::string(1, x.armor_color)}});
    s.emit(T::Armors2D,
           a.cap_stamp,
           {{"frame_w", a.frame_width},
            {"frame_h", a.frame_height},
            {"our_color", std::string(1, a.our_color)},
            {"armors", list}});
  }
  NeArmors3D_t b;
  // [AI实现] 以同一时间戳读取三维观测。
  if (read(NV_CHANNELS.armor3d_sPtr(), b) && s.fresh(T::Armors3D, b.cap_stamp))
  {
    Json list = Json::array();
    for (auto& x : b.armors)
      list.push_back({{"t", vec(x.t)}, {"q", quat(x.q)}, {"yaw", x.yaw}});
    s.emit(T::Armors3D,
           b.cap_stamp,
           {{"imu_quat", quat(b.imu_data.quat)},
            {"small_yaw_offset", vec(b.imu_data.SmallYawOriginOffset())}, // [AI实现]
            {"gimbal_to_camera",
             {{"t", vec(b.gimbal_to_camera.t())},
              {"q", quat(b.gimbal_to_camera.q())}}},
            {"aim_id", b.aim_id},
            {"armors", list}});
  }
  if (have_aim && s.fresh(T::Aim, c.cap_stamp)) // [AI实现]
  {
    auto& d = c.debug;
    Json  j = {{"has_target", c.has_target},
               {"armor_id", c.armor_id},
               {"all_armors", Json::array()}};
    if (c.has_target && !d.all_armors.empty())
    {
      Eigen::Vector2d center = Eigen::Vector2d::Zero();
      for (auto& x : d.all_armors)
      {
        j["all_armors"].push_back(vec(x));
        center += x.head<2>();
      }
      center /= d.all_armors.size();
      j["model_yaw"] = d.model_yaw;
      j["model_omega"] = d.model_omega;
      j["model_dis"] = d.model_dis;
      // === [AI实现] 开始 ===
      j["imm_phase"] = d.imm_phase;
      j["imm_mu0"] = d.imm_mu0;
      j["imm_mu1"] = d.imm_mu1;
      j["imm_mu2"] = d.imm_mu2;
      j["model_nis"] = d.model_nis;
      j["motion_cov_std"] = d.motion_cov_std;
      // === [AI实现] 结束 ===
      j["z3"] = 0.;
      for (size_t i = 0; i < d.all_armors.size() && i < 3; i++)
      {
        auto& x = d.all_armors[i];
        auto  n = std::to_string(i + 1);
        if (i < 2 || c.armor_id == "outpost")
          j["z" + n] = x.z();
        if (i < 2)
          j["r" + n] = (x.head<2>() - center).norm();
      }
    }
    // === [AI实现] 开始 ===
    // 姿态随落点同行，即使未采到同帧的 3D 包也不借用其他时刻的 IMU。
    if (paired && p.debug_info.impact_point && c.has_cap_imu &&
        c.cap_imu_data.receive_stamp == c.cap_stamp)
    {
      j["impact_point"] = vec(*p.debug_info.impact_point);
      j["impact_default_range"] = p.debug_info.impact_default_range;
      j["imu_quat"] = quat(c.cap_imu_data.quat.normalized());
      j["small_yaw_offset"] = vec(c.cap_imu_data.SmallYawOriginOffset());
    }
    // === [AI实现] 结束 ===
    s.emit(T::Aim, c.cap_stamp, j);
  }
  if (control && s.fresh(T::Control, p.control_stamp)) // [AI实现]
  {
    auto& r = p.reachable_range;
    s.emit(T::Control,
           p.control_stamp,
           {{"cap_stamp", std::to_string(ns(p.cap_stamp))},
            {"control_stamp", std::to_string(ns(p.control_stamp))},
            {"armor_id", p.armor_id},
            {"valid", p.valid},
            {"yaw_ref", p.yaw_ref},
            {"pitch_ref", p.pitch_ref},
            {"yaw_v_ref", p.yaw_v_ref},
            {"pitch_v_ref", p.pitch_v_ref},
            {"yaw_des", p.debug_info.yaw_des},
            {"pitch_des", p.debug_info.pitch_des},
            {"yaw_left_offset", p.valid ? r.yaw_left_offset : NAN},
            {"yaw_right_offset", p.valid ? r.yaw_right_offset : NAN},
            {"pitch_up_offset", p.valid ? r.pitch_up_offset : NAN},
            {"pitch_down_offset", p.valid ? r.pitch_down_offset : NAN}});
  }
  NeImuData_t i;
  if (NV_CHANNELS.imu_data_sPtr()->Receive(i) &&
      s.fresh(T::Imu, i.receive_stamp))
  {
    auto            q = i.quat.normalized();
    double          yaw = math::QuaternionToYaw(q);
    double          pitch = math::QuaternionToPitch(q);
    double          big_to_small_yaw = math::QuaternionToYaw(i.big_to_small.q());
    double          big_yaw = math::WrapToPi(yaw - big_to_small_yaw);
    Eigen::Vector3d small_yaw_offset = i.SmallYawOriginOffset();
    Eigen::Vector3d rates = Eigen::Vector3d::Constant(NAN);
    if (std::abs(std::cos(pitch)) > 1e-6)
      rates = math::BodyAngularVelocityToEulerRates(q, i.gyro);
    s.emit(T::Imu,
           i.receive_stamp,
           {{"quat", quat(q)},
            {"gyro", vec(i.gyro)},
            {"yaw", yaw},
            {"pitch", pitch},
            {"big_to_small_yaw", big_to_small_yaw},
            {"big_yaw", big_yaw},
            {"small_yaw_offset", vec(small_yaw_offset)},
            {"yaw_rate", rates.z()},
            {"pitch_rate", rates.y()}});
  }
  NeChannelData_t<NeRobotState_t> robot;
  if (NV_CHANNELS.robot_state_sPtr()->ReceiveRaw(robot) &&
      s.fresh(T::Robot, robot.header.stamp))
    s.emit(T::Robot,
           robot.header.stamp,
           {{"our_color", std::string(1, robot.data.our_color)},
            {"bullet_speed", robot.data.bullet_speed}});
  auto now = Clock::now();
  if (now - s.last[T::Profiler] >= 500ms)
  {
    s.last[T::Profiler] = now;
    Json rows = Json::array();
    NeCodeProfiler::ForEach([&](const std::string& name, NeCodeProfiler& p) {
      auto v = p.GetResult();
      auto hz = [](double dt) { return dt > 0 ? 1 / dt : NAN; };
      rows.push_back({{"name", name},
                      {"last_ms", v.GetLastDurationS() * 1000},
                      {"avg_ms", v.GetAvgDurationS() * 1000},
                      {"last_hz", hz(v.GetLastIntervalS())},
                      {"avg_hz", hz(v.GetAvgIntervalS())}});
    });
    s.emit(T::Profiler, now, {{"entries", rows}});
  }
  return paired ? std::optional{p.cap_stamp} : std::nullopt; // [AI实现]
}
} // namespace ne_vision
