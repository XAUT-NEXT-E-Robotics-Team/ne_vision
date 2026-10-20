#include <gtest/gtest.h>
#include "ne_vision/planner/ne_isla_planner.hpp"

namespace ne_vision
{
namespace
{
NeIslaPlannerConfig_t TestConfig()
{
  NeIslaPlannerConfig_t config;
  config.waypoint_num = 11;
  config.waypoint_T = 0.1;
  config.sample_num = 4;
  return config;
}

// 常速直线本身具有零加速度代价，优化后应重现原轨迹。
// 同时检查内部展开角、对外归一化角和速度，防止通过绕远路“平滑”跳变。
void CheckLinearTrajectory(const NeIslaPlannerTraj_t& traj,
                           double start, double speed, double pitch)
{
  for (int i = 0; i <= 100; ++i)
  {
    const double t = traj.max_time_s * i / 100.0;
    const double expected = start + speed * t;
    const auto raw = traj.s.polynomial().evaluateDerivatives<2>(t);
    EXPECT_NEAR(raw[0][0], expected, 1e-7);
    NeIslaPlannerTraj_t::State_t state;
    ASSERT_TRUE(traj.GetState(t, state));
    EXPECT_GE(state.p_yaw, -M_PI);
    EXPECT_LE(state.p_yaw, M_PI);
    EXPECT_NEAR(state.p_yaw, math::WrapToPi(expected), 1e-7);
    EXPECT_NEAR(state.v_yaw, speed, 1e-6);
    EXPECT_NEAR(state.a_yaw, 0.0, 1e-5);
    EXPECT_NEAR(state.p_pitch, math::WrapToPi(pitch), 1e-7);
    EXPECT_NEAR(state.v_pitch, 0.0, 1e-6);
  }
}

TEST(IslaAngles, UnwrapsBothDirectionsAndMultipleTurns)
{
  for (double direction : {-1.0, 1.0})
    for (double speed_magnitude : {0.4, 4.0 * M_PI})
    {
      NeIslaPlanner planner(TestConfig());
      const double start = direction * (M_PI - 0.13);
      const double speed = direction * speed_magnitude;
      Eigen::Vector4d initial(start, speed, 0.2, 0.0);
      NeIslaPlannerTraj_t traj;
      ASSERT_TRUE(planner.Plan([&](double t) {
        return Eigen::Vector2d(math::WrapToPi(start + speed * t), 0.2);
      }, 0.0, initial, traj));
      CheckLinearTrajectory(traj, start, speed, 0.2);
    }
}

TEST(IslaAngles, ReusesUnwrappedInitialStateAcrossCalls)
{
  NeIslaPlanner planner(TestConfig());
  const double start = M_PI - 0.03;
  const double speed = 1.0;
  const double delta = 0.08;
  NeIslaPlannerTraj_t first, second;
  ASSERT_TRUE(planner.Plan([&](double t) {
    return Eigen::Vector2d(math::WrapToPi(start + speed * t), 0.1);
  }, 0.0, Eigen::Vector4d(start, speed, 0.1, 0.0), first));
  // 默认状态故意使用不同角度，确认使用的是旧样条的连续初值。
  ASSERT_TRUE(planner.Plan([&](double t) {
    return Eigen::Vector2d(math::WrapToPi(start + speed * (delta + t)), 0.1);
  }, delta, Eigen::Vector4d(0.0, 0.0, 0.0, 0.0), second));
  CheckLinearTrajectory(second, start + speed * delta, speed, 0.1);
}

TEST(IslaAngles, WrapsOutputPositionsWithoutChangingDerivatives)
{
  NeIslaPlannerTraj_t traj;
  SplineTrajectory::CubicSplineND<2>::CoefficientMatrix points(2, 2);
  points << M_PI - 0.1, -M_PI + 0.1,
            M_PI + 0.1, -M_PI - 0.1;
  SplineTrajectory::BoundaryConditions<2> boundary;
  boundary.start_velocity << 0.2, -0.2;
  boundary.end_velocity = boundary.start_velocity;
  traj.s = SplineTrajectory::CubicSplineND<2>({1.0}, points, 0.0, boundary);
  traj.max_time_s = 1.0;
  for (double t : {0.0, 0.49, 0.51, 1.0})
  {
    NeIslaPlannerTraj_t::State_t state;
    ASSERT_TRUE(traj.GetState(t, state));
    EXPECT_NEAR(state.p_yaw, math::WrapToPi(M_PI - 0.1 + 0.2 * t), 1e-10);
    EXPECT_NEAR(state.p_pitch, math::WrapToPi(-M_PI + 0.1 - 0.2 * t), 1e-10);
    EXPECT_NEAR(state.v_yaw, 0.2, 1e-10);
    EXPECT_NEAR(state.v_pitch, -0.2, 1e-10);
    EXPECT_NEAR(state.a_yaw, 0.0, 1e-10);
    EXPECT_NEAR(state.a_pitch, 0.0, 1e-10);
  }
}

TEST(IslaAngles, InvalidTrajectoryDoesNotProduceState)
{
  NeIslaPlannerTraj_t traj;
  NeIslaPlannerTraj_t::State_t state;
  EXPECT_FALSE(traj.GetState(0.0, state));
}
} // namespace
} // namespace ne_vision
