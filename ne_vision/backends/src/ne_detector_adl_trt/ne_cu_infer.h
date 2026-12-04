#ifndef NE_INFER_H
#define NE_INFER_H

#include <cstdint>
#include <cstddef>
#include <string>
#include <vector>

#include <NvInfer.h>
#include <cuda_runtime_api.h>
#include <opencv2/core.hpp>

#include "ne_log_cu.h"

namespace ne_vision
{

namespace backend
{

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

class NeCudaInfer : public InferBase
{
public:
  NeCudaInfer() = default;
  NeCudaInfer(const int device);
  ~NeCudaInfer() override;
  bool initModule(const std::string engine_or_plan_file,
                  const int         batch_size,
                  const int         num_classes) override;
  void uninitmodel();
  std::vector<std::vector<Object>> dointerfence(std::vector<cv::Mat>& frames,
                                                float nms_thresold,
                                                float conf_thresold) override;

  // 拿netron看看
  inline static constexpr const char* kInputTensorName = "images";
  inline static constexpr const char* kOutputTensorName = "output";

  int              num_classes = 22;
  int              batch_size = 1;
  const static int kInputH = 640;
  const static int kInputW = 640;

private:
  TRTLogger          ne_logger;
  nvinfer1::IRuntime*          run_time = nullptr;
  nvinfer1::ICudaEngine*       engine = nullptr;
  nvinfer1::IExecutionContext* context = nullptr;
  void*              buffer[2] = {nullptr, nullptr};
  nvinfer1::Dims      input_dim;
  nvinfer1::Dims      output_dim;
  uint8_t*           image_host = nullptr;
  uint8_t*           image_device = nullptr;
  size_t             image_capacity_bytes_ = 0;
  float*             output = nullptr;
  int                inter_frame_compensation = 0;
  bool               _is_inited = false;
  int                inputIndex = -1;
  int                outputIndex = -1;
  int                output_size = -1;
  bool               input_is_half_ = false;

private:
  bool ensureImageCapacity(size_t bytes);
  // void nms(std::vector<Object> &input_boxes, float &nms_threshold);
  void   postprocess(std::vector<std::vector<Object>>& batch_res,
                     std::vector<cv::Mat>&             frames,
                     float&                            conf_threshold,
                     float&                            nms_threshold);
  void   decoder(std::vector<Object>& res,
                 cv::Mat&             frame,
                 float*               pdata,
                 float&               conf_thresold,
                 float&               nms_thresold);
  double sigmoid(double x);
  double cal_iou(const cv::Rect& r1, const cv::Rect& r2);
  int    get_width();
  int    get_height();
};
} // namespace backend
} // namespace ne_vision
#endif
