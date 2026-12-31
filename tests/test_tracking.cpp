// === [AI实现] 开始 ===
#include <gtest/gtest.h>
#include <random>
#include "ne_vision/ne_channals.hpp"
#include "ne_vision/planner/ne_planner.hpp"
#include "ne_vision/tracker/ne_tracker_3d.hpp"
#include "ne_vision/models/ne_sion_model.hpp"
#include "ne_vision/tracker/ne_tracker_2d.hpp"
#include "ne_vision/utils/ne_device_clock_mapper.hpp"
#ifdef NV_TEST_HIK
#include <MvCameraControl.h>
#include "ne_hik_driver/ne_hik_driver.hpp"
#endif

namespace ne_vision
{
using namespace std::chrono_literals;
using Frame = interfaces::NeArmors3D_t;
using Model = sion::NeSionModel;
using Phase = Model::FilterPhase;

// [AI实现] 100 Hz，20 ppm 频差，持续超过一小时。测量去掉预热后的绝对时间误差。
TEST(DeviceClock, JitterAndDrift)
{
  NeDeviceClockMapper mapper;
  std::mt19937 rng(42);
  std::uniform_int_distribution<int> jitter(0, 5000);
  double sum = 0;
  for (int i = 0; i < 400120; ++i)
  {
    const auto t = NeDeviceClockMapper::TimePoint{} + 10ms * i;
    const auto host = t + std::chrono::microseconds(jitter(rng));
    const auto stamp = mapper.Map(1ULL + i * 10000200ULL, 1000000000, host);
    ASSERT_LE(stamp, host);
    if (i >= 120)
      sum += std::pow(std::chrono::duration<double, std::milli>(stamp - t).count(), 2);
  }
  const double rms = std::sqrt(sum / 400000);
  RecordProperty("rms_us", int(rms * 1000));
  EXPECT_LT(rms, 0.2);
}

// [AI实现] 两种回绕、前跳、停顿、无效设备时钟。
TEST(DeviceClock, WrapAndReset)
{
  NeDeviceClockMapper mapper;
  const NeDeviceClockMapper::TimePoint t{};
  for (uint64_t limit : {uint64_t(UINT32_MAX), UINT64_MAX})
  {
    mapper.Reset();
    EXPECT_EQ(mapper.Map(limit - 4999, 1000000, t), t);
    EXPECT_EQ(mapper.Map(5000, 1000000, t + 14ms), t + 10ms);
    EXPECT_NEAR(mapper.LastJitterMs(), 4., 1e-6);
    EXPECT_EQ(mapper.Map(15000, 1000000, t + 95ms), t + 95ms);
    EXPECT_EQ(mapper.LastJitterMs(), 0.);
    EXPECT_EQ(mapper.Map(115000, 1000000, t + 96ms), t + 96ms);
    EXPECT_EQ(mapper.Map(1, 1000000, t + 100ms), t + 100ms);
    EXPECT_EQ(mapper.Map(0, 1000000, t + 101ms), t + 101ms);
    EXPECT_EQ(mapper.Map(1, 0, t + 102ms), t + 102ms);
  }
}

#ifdef NV_TEST_HIK
// [AI实现] 不开设备，向真实回调输入一像素帧，入口时刻应位于两次读钟之间。
TEST(Hik, ExposureMidpoint)
{
  using Clock = std::chrono::steady_clock;
  Clock::time_point stamp;
  drivers::NeHikDriverParams_t params;
  params.exposure_us = 6000;
  drivers::NeHikDriver driver("test", [&](cv::Mat&, auto t) { stamp = t; }, params);
  MV_FRAME_OUT frame{};
  unsigned char byte = 0;
  frame.pBufAddr = &byte;
  auto& info = frame.stFrameInfo;
  info.nExtendWidth = info.nExtendHeight = info.nFrameLen = 1;
  info.enPixelType = PixelType_Gvsp_Mono8;
  for (float exp : {8001.f, 0.f, std::numeric_limits<float>::quiet_NaN()})
  {
    info.fExposureTime = exp;
    const auto before = Clock::now();
    driver.onFrame(&frame);
    const auto after = Clock::now();
    const auto entry = stamp + (exp > 0 ? 4001us : 3000us);
    EXPECT_LE(before, entry);
    EXPECT_LE(entry, after);
  }
}
#endif

// [AI实现] 分离姿态本底噪声和纯偏航产生的同步误差，并检查互协方差。
TEST(MotionCov, Tangential)
{
  const Eigen::Vector3d p(3, 4, 0.2), w(0, 0, 10);
  const Eigen::Matrix4d base = 1e-4 * Eigen::Matrix4d::Identity();
  EXPECT_EQ(ComputeMotionAwareCov(base, p, Eigen::Vector3d::Zero(), 0, .0025), base);
  const auto still = ComputeMotionAwareCov(base, p, Eigen::Vector3d::Zero(), .003, .0025);
  const auto moving = ComputeMotionAwareCov(base, p, w, .003, .0025);
  const Eigen::Vector4d tangent(-4, 3, 0, 1);
  EXPECT_TRUE((moving - still).isApprox(.025 * .025 * tangent * tangent.transpose()));
  EXPECT_TRUE(moving.isApprox(moving.transpose()));
  EXPECT_TRUE(ComputeMotionAwareCov(base, p, w * NAN, .003, .0025).isApprox(still));
}

// [AI实现] 构造每帧朝向相机的最近标记，旋转经过板间边界时切换编号。
static Frame observation(double yaw, double distance = 3., double y = 0.)
{
  Frame frame{};
  auto& a = frame.armors.emplace_back();
  const double angle = M_PI + std::remainder(yaw - M_PI, M_PI / 2);
  a.yaw = math::WrapToPi(angle);
  a.t << distance + .3 * std::cos(angle), y + .3 * std::sin(angle), .2;
  a.q.setIdentity();
  a.static_z_var = std::pow(.003 * distance, 2);
  const double depth_var = std::pow(.01 * distance * distance, 2);
  const double lat_var = std::pow(.002 * distance, 2);
  a.cov.setZero();
  a.cov.diagonal() << depth_var, lat_var, a.static_z_var, .0009;
  a.static_rad_var = a.RadialVariance(a.cov);
  return frame;
}

namespace sion
{
// [AI实现] 只在测试中读取实际生成的单步 Q。
struct SionTestAccess
{
  // [AI实现] 比较不同距离下稳态标量阶跃的 63.2% 响应时间。
  static void checkStep(Frame frame)
  {
    NeSionModel model(frame);
    auto& a = frame.armors.front();
    a.cov *= 10;
    for (int i = 0; i < 500; ++i)
      model.updateStaticVariance(a);
    NeSionModel::ErrorStateMat_t q;
    model.computeQ(.01, 1, 1, q);
    EXPECT_EQ(q(Z1_IDX, Z1_IDX), q(Z2_IDX, Z2_IDX));
    EXPECT_EQ(q(R1_IDX, R1_IDX), q(R2_IDX, R2_IDX));
    for (auto index : {Z1_IDX, R1_IDX})
    {
      const double r = index == Z1_IDX ? a.static_z_var : a.static_rad_var;
      const double tau = index == Z1_IDX ? .2 : .8;
      double p = r, x = 0;
      for (int i = -1000; i < std::lround(tau / .01); ++i)
      {
        p += q(index, index);
        const double gain = p / (p + r);
        p *= 1 - gain;
        if (i >= 0)
          x += gain * (1 - x);
      }
      EXPECT_NEAR(x, 1 - std::exp(-1.), 1e-7);
    }
  }

  // [AI实现] 纯高度残差具有标量闭式解，可直接验证降权与拒绝。
  static void checkGate(Frame frame)
  {
    Model model(frame);
    auto& m = model.models_[0];
    auto& a = frame.armors.front();
    const double p = m.esikf_data.eP(Z1_IDX, Z1_IDX);
    const double r = a.cov(2, 2);
    const double dz = std::sqrt(19 * (p + r));
    a.t.z() += dz;
    model.updateOnce(a, m, true);
    EXPECT_NEAR(m.last_nis, 19, 1e-7);
    EXPECT_NEAR(m.esikf_data.x.z1, .2 + p * dz / (p + 2 * r), 1e-9);
    const auto before = m.esikf_data.x;
    a.t.z() += 1;
    model.updateOnce(a, m, true);
    EXPECT_GE(m.last_nis, 45);
    EXPECT_EQ(m.divergence_count, 1);
    EXPECT_DOUBLE_EQ((m.esikf_data.x - before).norm(), 0.);
    model.phase_ = Phase::IMM_TRACKING;
    m.esikf_data.x.R1 = .7;
    model.Update(frame);
    EXPECT_EQ(model.GetPhase(), Phase::INIT_MULTI_HYPOTHESIS);
    EXPECT_EQ(model.GetState().R1, .3);
    EXPECT_EQ(m.divergence_count, 0);
    EXPECT_FALSE(m.is_diverged);
  }

  // [AI实现] 检查跨越 ±π 时的均值和协方差，不应把相差 0.02 的角度当成整圈。
  static void checkMix(Model& model)
  {
    model.mode_probs_ = {.5, .25, .25};
    for (int i = 0; i < 3; ++i)
    {
      auto& data = model.models_[i].esikf_data;
      data.x.yaw = i ? -M_PI + .01 : M_PI - .01;
      data.eP.setIdentity();
    }
    model.mix(.01);
    EXPECT_NEAR(std::abs(model.meanState(model.mode_probs_).yaw), M_PI, .002);
    for (const auto& m : model.models_)
    {
      const auto& p = m.esikf_data.eP;
      EXPECT_GT(p(YAW_IDX, YAW_IDX), 1.);
      EXPECT_LT(p(YAW_IDX, YAW_IDX), 1.001);
      EXPECT_TRUE(p.isApprox(p.transpose()));
    }
  }
};
} // namespace sion

// [AI实现] 旧配置不含时间常数，验证默认值及运动膨胀隔离。
TEST(Sion, StaticStep)
{
  ASSERT_TRUE(NV_PARAM.LoadFromFile("ne_vision/config/config.yaml"));
  for (double d : {2., 5.})
    sion::SionTestAccess::checkStep(observation(M_PI, d));
}

// [AI实现] 正反高速冷启动、切板和连续拒绝重置。
TEST(Sion, SpinAndReset)
{
  ASSERT_TRUE(NV_PARAM.LoadFromFile("adapters/ne_vision_reality/config/config.yaml"));
  for (double w : {-10., 10.})
  {
    Model model(observation(M_PI));
    for (int i = 1; i <= 100; ++i)
    {
      const double yaw = M_PI + .01 * i * w;
      model.Predict(.01);
      model.Update(observation(yaw));
      EXPECT_EQ(model.GetPhase(), i < 10 ? Phase::INIT_MULTI_HYPOTHESIS : Phase::IMM_TRACKING);
      if (i >= 10)
      {
        EXPECT_NEAR(math::WrapToPi(model.GetState().yaw - yaw), 0., .05);
        EXPECT_NEAR(model.GetState().omega, w, .5);
      }
    }
    model.Predict(.01);
    const auto predicted_probs = model.GetModeProbs();
    model.Update({});
    EXPECT_EQ(predicted_probs, model.GetModeProbs());
    EXPECT_EQ(model.GetPhase(), Phase::IMM_TRACKING);
    for (int i = 1; i <= 5; ++i)
    {
      model.Predict(.01);
      const auto pred = model.GetState();
      model.Update(observation(M_PI, 3, 50));
      if (i < 5)
        EXPECT_NEAR((model.GetState() - pred).norm(), 0., 1e-10);
    }
    EXPECT_EQ(model.GetPhase(), Phase::INIT_MULTI_HYPOTHESIS);
    EXPECT_EQ(model.GetState().omega, 0.);
  }
}

// [AI实现] 分别施加横向加速和旋转反向，记录机动阶段峰值及恢复后的概率。
TEST(Sion, ModeSwitch)
{
  ASSERT_TRUE(NV_PARAM.LoadFromFile("adapters/ne_vision_reality/config/config.yaml"));
  for (int mode : {1, 2})
  {
    double yaw = M_PI, y = 0, speed = 0, w = mode == 2 ? 4 : 0;
    Model model(observation(yaw));
    double peak = 0;
    int switch_frame = -1;
    for (int i = 0; i < 400; ++i)
    {
      if (i >= 100 && i < 120)
      {
        if (mode == 1)
          speed += .15;
        else
          w -= .4;
      }
      y += .01 * speed;
      yaw += .01 * w;
      model.Predict(.01);
      model.Update(observation(yaw, 3, y));
      const auto mu = model.GetModeProbs();
      EXPECT_NEAR(mu[0] + mu[1] + mu[2], 1., 1e-10);
      if (i >= 10)
        ASSERT_EQ(model.GetPhase(), Phase::IMM_TRACKING);
      if (i >= 100 && i < 130)
      {
        peak = std::max(peak, mu[mode]);
        if (mu[mode] > .5 && switch_frame < 0)
          switch_frame = i - 99;
      }
    }
    RecordProperty("switch_frames_" + std::to_string(mode), switch_frame);
    RecordProperty("peak_percent_" + std::to_string(mode), int(100 * peak));
    RecordProperty("steady_percent_" + std::to_string(mode), int(100 * model.GetModeProbs()[0]));
    EXPECT_GE(switch_frame, 1);
    EXPECT_LE(switch_frame, 15);
    EXPECT_GT(model.GetModeProbs()[0], .5);
  }
}

// [AI实现] 额外记录完整滤波器的阶跃响应。交替换板和中心耦合会改变实际响应时间。
TEST(Sion, CoupledStep)
{
  ASSERT_TRUE(NV_PARAM.LoadFromFile("adapters/ne_vision_reality/config/config.yaml"));
  // [AI实现] 对照组仅将水平噪声改为各向同性，保持轨迹、增益公式与采样时刻相同。
  for (bool isotropic : {false, true})
  {
    for (int distance : {2, 5})
    {
      Model model(observation(M_PI, distance));
      int z_frame = 0, r_frame = 0;
      constexpr double threshold = .01 * (1 - 1 / M_E);
      for (int i = -999; i <= 500; ++i)
      {
        auto frame = observation(M_PI + (i + 1000) * .06, distance);
        auto& a = frame.armors.front();
        if (isotropic)
        {
          a.cov(1, 1) = a.cov(0, 0);
          a.static_rad_var = a.RadialVariance(a.cov);
        }
        if (i > 0)
          a.t += Eigen::Vector3d(.01 * std::cos(a.yaw), .01 * std::sin(a.yaw), .01);
        model.Predict(.01);
        model.Update(frame);
        if (i <= 0)
          continue;
        ASSERT_EQ(model.GetPhase(), Phase::IMM_TRACKING);
        const auto x = model.GetState();
        if (!z_frame && .5 * (x.z1 + x.z2) >= .2 + threshold)
          z_frame = i;
        if (!r_frame && .5 * (x.R1 + x.R2) >= .3 + threshold)
          r_frame = i;
      }
      const std::string name = (isotropic ? "iso_" : "aniso_") + std::to_string(distance);
      RecordProperty("z_ms_at_" + name, z_frame * 10);
      RecordProperty("r_ms_at_" + name, r_frame * 10);
      EXPECT_GT(z_frame, 0);
      EXPECT_GT(r_frame, 0);
    }
  }
}

// [AI实现] 两级门限和物理越界。
TEST(Sion, RobustGate)
{
  ASSERT_TRUE(NV_PARAM.LoadFromFile("adapters/ne_vision_reality/config/config.yaml"));
  sion::SionTestAccess::checkGate(observation(M_PI));
}

// [AI实现] 圆均值与混合协方差。
TEST(Sion, CircularMean)
{
  ASSERT_TRUE(NV_PARAM.LoadFromFile("adapters/ne_vision_reality/config/config.yaml"));
  Model model(observation(M_PI));
  sion::SionTestAccess::checkMix(model);
}
// [AI实现] 固定小 Yaw 系目标，只改变最新 IMU，实际经过 Plan 的预测与反算。
class StaticArmor final : public interfaces::NeAimPredictorBase
{
public:
  Eigen::Vector3d target{3.2, -0.8, 0.35};
  interfaces::NeImuData_t latest{};
  bool Init() override
  {
    UpdateNewestImuData(latest);
    return true;
  }
  void Predict(double, const interfaces::NeImuData_t&, Eigen::Vector3d& position,
               double& yaw, Eigen::Vector3d& velocity) const override
  {
    position = target;
    yaw = std::atan2(target.y(), target.x());
    velocity.setZero();
  }
};

TEST(Impact, RoundTripAndCapturePose)
{
  ASSERT_TRUE(NV_PARAM.LoadFromFile("adapters/ne_vision_reality/config/config.yaml"));
  NV_PARAM["auto_aim"]["ne_planner"]["muzzle_yaw_offset_deg"] = 2.7;
  NV_PARAM["auto_aim"]["ne_planner"]["muzzle_pitch_offset_deg"] = -1.4;
  NV_PARAM["hardware"]["muzzle"]["gimbal_to_muzzle"]["t"]["x"] = .15;
  NePlanner planner("test");
  NV_CHANNELS.robot_state_sPtr()->Transmit(interfaces::NeRobotState_t{'B', 23.});
  auto predictor = std::make_shared<StaticArmor>();
  interfaces::NeAimState_t a{};
  a.cap_stamp = std::chrono::steady_clock::now();
  a.has_target = a.has_cap_imu = true;
  a.armor_id = "1";
  a.aim_predictor = predictor;
  auto& cap = a.cap_imu_data;
  cap.receive_stamp = a.cap_stamp;
  cap.quat.setIdentity();
  cap.gyro.setZero();
  cap.acc.setZero();
  cap.big_to_small.t() << .16, -.04, 0.;
  cap.big_to_small.q() = math::EulerToQuaternion(0, 0, .32);
  predictor->latest = cap;
  predictor->latest.receive_stamp += 20ms;
  interfaces::NeGimbalControlRef_t out{};
  auto plan = [&] {
    NV_CHANNELS.aim_state_sPtr()->Transmit(a, a.cap_stamp);
    planner.Plan();
    ASSERT_TRUE(NV_CHANNELS.gimbal_control_ref_sPtr()->Receive(out));
    ASSERT_EQ(out.cap_stamp, a.cap_stamp);
    ASSERT_TRUE(out.debug_info.impact_point.has_value());
    ASSERT_FALSE(out.debug_info.impact_default_range);
  };
  double worst = 0.0;
  for (double z : {0.35, -0.45})
  {
    predictor->target.z() = z;
    ASSERT_NO_FATAL_FAILURE(plan());
    const auto yaw = out.debug_info.yaw_des;
    const auto pitch = out.debug_info.pitch_des;
    EXPECT_NEAR(yaw, std::atan2(-.8, 3.2) + math::DegToRad(2.7), 1e-10);
    cap.quat = math::EulerToQuaternion(.03, pitch, yaw);
    const Eigen::Vector3d expected = predictor->target + cap.SmallYawOriginOffset();
    for (double turn : {0., .25, -.18})
    {
      predictor->latest.quat = math::EulerToQuaternion(0, pitch - turn, yaw + turn);
      ASSERT_NO_FATAL_FAILURE(plan());
      const double error = (*out.debug_info.impact_point - expected).norm();
      worst = std::max(worst, error);
      EXPECT_LT(error, .002);
    }
  }
  RecordProperty("worst_error_nm", int(worst * 1e9));
}

TEST(Impact, TrackerFallbackAndInvalidSamples)
{
  ASSERT_TRUE(NV_PARAM.LoadFromFile("adapters/ne_vision_reality/config/config.yaml"));
  NePlanner planner("test");
  NeTracker3D tracker("test");
  Frame f{};
  f.imu_data.quat.setIdentity();
  f.imu_data.acc.setZero();
  f.imu_data.gyro.setZero();
  interfaces::NeGimbalControlRef_t out{};
  auto run = [&](auto delay, double speed) {
    f.cap_stamp = std::chrono::steady_clock::now();
    f.imu_data.receive_stamp = f.cap_stamp + delay;
    NV_CHANNELS.robot_state_sPtr()->Transmit(interfaces::NeRobotState_t{'B', speed});
    NV_CHANNELS.armor3d_sPtr()->Transmit(f, f.cap_stamp);
    tracker.Track();
    planner.Plan();
    ASSERT_TRUE(NV_CHANNELS.gimbal_control_ref_sPtr()->Receive(out));
    ASSERT_EQ(out.cap_stamp, f.cap_stamp);
    EXPECT_FALSE(out.valid);
  };
  ASSERT_NO_FATAL_FAILURE(run(0ns, 20.));
  ASSERT_TRUE(out.debug_info.impact_point);
  EXPECT_TRUE(out.debug_info.impact_default_range);
  EXPECT_NEAR(out.debug_info.impact_point->x(), 3., 1e-9);
  EXPECT_LT(out.debug_info.impact_point->z(), 0.);
  ASSERT_NO_FATAL_FAILURE(run(1ns, 20.));
  EXPECT_FALSE(out.debug_info.impact_point);
  ASSERT_NO_FATAL_FAILURE(run(0ns, 1.));
  EXPECT_FALSE(out.debug_info.impact_point);
  f.imu_data.quat.coeffs().setZero();
  ASSERT_NO_FATAL_FAILURE(run(0ns, 20.));
  EXPECT_FALSE(out.debug_info.impact_point);
}
} // namespace ne_vision
// === [AI实现] 结束 ===
