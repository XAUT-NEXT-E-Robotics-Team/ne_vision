// Author: NJQ
// Eidtor: ZiYu

#pragma once

#include <openvino/openvino.hpp>
#include <opencv2/opencv.hpp>

namespace ne_vision
{
namespace backends
{

using namespace cv;
using namespace std;

struct Object
{
  cv::Rect_<float> rect;
  float            landmarks[8];
  int              label;
  float            prob;
  int              color;
  double           length;
  double           width;
  double           ratio;
};

class InferBase
{
public:
  virtual ~InferBase() = default;
  // virtual void infer(cv::Mat img, int detect_color) = 0;
  virtual bool initModule(const std::string engine_or_plan_file,
                          const int         batch_size,
                          const int         num_classes) = 0;
  // 返回每一帧的检测结果，使用基类内定义的 Object 类型以统一不同后端
  virtual std::vector<std::vector<Object>>
                      dointerfence(std::vector<cv::Mat>& frames,
                                   float                 nms_thresold,
                                   float                 conf_thresold) = 0;
  std::vector<Object> tmp_objects;
};

class OpenvinoInfer : public InferBase
{
public:
  OpenvinoInfer() = default;
  OpenvinoInfer(const string& model_path_xml,
                const string& model_path_bin,
                const string& device);

  bool initModule(const std::string engine_or_plan_file,
                  int               batch_size,
                  int               num_classes) override;

  std::vector<std::vector<Object>> dointerfence(std::vector<cv::Mat>& frames,
                                                float nms_threshold,
                                                float conf_threshold) override;

private:
  const int IMAGE_HEIGHT = 640;
  const int IMAGE_WIDTH = 640;

  double              ans = 0;
  std::vector<double> ious;
  std::vector<Object> objects;

  std::shared_ptr<ov::Model>        model;
  ov::Core                          core;
  ov::preprocess::PrePostProcessor* ppp = nullptr;
  ov::CompiledModel                 compiled_model;
  ov::Shape                         input_shape;
  std::string                       device_;

  double sigmoid(double x)
  {
    return x > 0 ? 1.0 / (1.0 + exp(-x)) : exp(x) / (1.0 + exp(x));
  }
};

} // namespace backends
} // namespace ne_vision
