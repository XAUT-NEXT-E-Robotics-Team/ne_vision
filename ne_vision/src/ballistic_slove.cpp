#include "ne_vision/ballistic_compensation/ballistic_slove.hpp"
#include <cstdio>

Com_ps  g_com_ps;
Com_ps* Com_ptr_ = &g_com_ps;

namespace YUKINO
{
BallisticModel::BallisticModel() {}
BallisticModel::~BallisticModel() {}
Com_ps* BallisticModel::judgeK1()
{
  if (Com_ptr_->ball_type == "small")
  {
    Com_ptr_->K1 = SMALL_BALL_K1;
  }
  else
  {
    Com_ptr_->K1 = BIG_BALL_K1;
  }
  // std::cout << Com_ptr_->K1 << std::endl;
  return Com_ptr_;
}

bool BallisticModel::Cal_OssneHeight(double  x,
                                     double  cal_pitch,
                                     double& ossne_height)
{
  ossne_height = 0.0;
  double flight_time = 0.0;
  if (!get_ft(x, cal_pitch, flight_time))
    return false;

  ossne_height = std::sin(cal_pitch) * Com_ptr_->muzzle_v * flight_time -
                 0.5 * GRAVITY * flight_time * flight_time;
  return std::isfinite(ossne_height);
}

bool BallisticModel::get_ft(double x, double cal_pitch, double& flight_time)
{
  constexpr double kMinDenominator = 1e-12;
  flight_time = 0.0;
  if (!Com_ptr_ || !std::isfinite(x) || !std::isfinite(cal_pitch) ||
      !std::isfinite(Com_ptr_->K1) || !std::isfinite(Com_ptr_->muzzle_v))
    return false;

  const double denominator =
      Com_ptr_->K1 * std::cos(cal_pitch) * Com_ptr_->muzzle_v;
  if (std::abs(denominator) < kMinDenominator)
    return false;

  flight_time = std::expm1(x * Com_ptr_->K1) / denominator;
  if (!std::isfinite(flight_time))
    return false;

  Com_ptr_->ft = flight_time;
  return true;
}

bool BallisticModel::Cal_TargetposPitch(double  x,
                                        double  ossne_height,
                                        double  x_offset,
                                        double  ossne_offset,
                                        double& cal_pitch)
{
  cal_pitch = 0.0;
  if (!std::isfinite(x) || !std::isfinite(ossne_height) ||
      !std::isfinite(x_offset) || !std::isfinite(ossne_offset))
    return false;

  double aim_ossne = ossne_height;
  for (int i = 0; i < MAX_ITERATION_COUNT; i++)
  {
    cal_pitch = std::atan2(aim_ossne, x);
    double drop_ossne_height = 0.0;
    const double flight_distance =
        x - (std::cos(cal_pitch) * x_offset -
             std::sin(cal_pitch) * ossne_offset);
    if (!Cal_OssneHeight(flight_distance, cal_pitch, drop_ossne_height))
      return false;

    const double error = ossne_height - drop_ossne_height;
    aim_ossne += error * ITERATE_SCALE_FACTOR;
    if (!std::isfinite(aim_ossne) || !std::isfinite(error))
      return false;
    if (std::abs(error) < PRECISION)
      break;
  }

  cal_pitch = -cal_pitch;
  return std::isfinite(cal_pitch);
}

} // namespace YUKINO
