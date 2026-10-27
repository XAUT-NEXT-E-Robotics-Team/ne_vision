#ifndef MODEL_HPP
#define MODEL_HPP
#include "ne_vision/ballistic_compensation/model_param.hpp"
#include <cmath>
#include <memory.h>
#include <functional>
#include <vector>
#include <Eigen/Core>
#include <Eigen/Dense>

namespace YUKINO
{
class BallisticModel
{
public:
  BallisticModel();
  ~BallisticModel();
  bool Cal_OssneHeight(double x,
                       double cal_pitch,
                       double& ossne_height); // x 为击打距离，即为aim_distance
  Com_ps* judgeK1();
  bool get_ft(double x, double cal_pitch, double& flight_time);

  // 计算补偿结果pitch
  // 需要注意的一点是弹丸并不是从云台直接的发射出去的，需要加上从云台到枪口的偏移（x方向为水平方向，Ossne为垂直方向）
  bool Cal_TargetposPitch(double x,
                          double ossne_height,
                          double x_offset,
                          double ossne_offset,
                          double& cal_pitch); // 计算pitch
};
} // namespace YUKINO
#endif
