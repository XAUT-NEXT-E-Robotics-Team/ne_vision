#include "ne_cu_infer.h"
#include "ne_preprocess.h"
#include "ne_public.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstring>
#include <cstdlib>
#include <fstream>

#include <opencv2/dnn.hpp>

namespace ne_vision
{

namespace backend
{
NeCudaInfer::NeCudaInfer(const int device) { CHECK(cudaSetDevice(device)); }
NeCudaInfer::~NeCudaInfer() { uninitmodel(); }

double NeCudaInfer::sigmoid(double x)
{
  if (x > 0)
  {
    return 1.0 / (1.0 + exp(-x));
  }
  else
  {
    return exp(x) / (1.0 + exp(x));
  }
}

double NeCudaInfer::cal_iou(const cv::Rect& r1, const cv::Rect& r2)
{
  float x_left = std::fmax(r1.x, r2.x);
  float y_top = std::fmax(r1.y, r2.y);
  float x_right = std::fmin(r1.x + r1.width, r2.x + r2.width);
  float y_bottom = std::fmin(r1.y + r1.height, r2.y + r2.height);

  if (x_right < x_left || y_bottom < y_top)
  {
    return 0.0;
  }

  double in_area = (x_right - x_left) * (y_bottom - y_top);
  double un_area = r1.area() + r2.area() - in_area;

  return in_area / un_area;
}

bool NeCudaInfer::initModule(const std::string engine_or_plan_file,
                             const int         batch_size,
                             const int         num_classes)
{
  this->batch_size = batch_size;
  this->num_classes = num_classes;
  char*         trtModelStream{nullptr};
  size_t        size{0};
  std::ifstream file(engine_or_plan_file, std::ios::binary);
  if (file.good())
  {
    file.seekg(0, std::ios::end);
    size = file.tellg();
    file.seekg(0, std::ios::beg);
    trtModelStream = new char[size];
    assert(trtModelStream);
    file.read(trtModelStream, size);
    file.close();
  }
  else
  {
    this->ne_logger.log(nvinfer1::ILogger::Severity::kERROR, "Engine bad file");
    return false;
  }
  this->run_time = nvinfer1::createInferRuntime(this->ne_logger);
  assert(run_time != nullptr);
  // 反序列化
  this->engine = this->run_time->deserializeCudaEngine(trtModelStream, size);
  assert(this->engine != nullptr);

  this->context = this->engine->createExecutionContext();
  assert(context != nullptr);

  delete[] trtModelStream;
  // 显式batch
  this->input_dim =
      this->engine->getTensorShape(kInputTensorName); //[1,3,640,640]
  this->input_dim.d[0] = batch_size;

  this->output_dim = this->engine->getTensorShape(kOutputTensorName);
  this->context->setInputShape(kInputTensorName, input_dim);
  this->output_size = output_dim.d[1] * output_dim.d[2];
  int IOtensorsNum = engine->getNbIOTensors();
  assert(IOtensorsNum == 2);
  for (int i = 0; i < IOtensorsNum; i++)
  {
    if (!strcmp(this->engine->getIOTensorName(i), kInputTensorName))
    {
      this->inputIndex = i;
      const auto input_type = this->engine->getTensorDataType(kInputTensorName);
      if (input_type != nvinfer1::DataType::kFLOAT &&
          input_type != nvinfer1::DataType::kHALF)
      {
        this->ne_logger.log(nvinfer1::ILogger::Severity::kERROR,
                            "Only FP32/FP16 TensorRT input is supported");
        return false;
      }
      input_is_half_ = input_type == nvinfer1::DataType::kHALF;
    }
    else if (!strcmp(this->engine->getIOTensorName(i), kOutputTensorName))
    {
      this->outputIndex = i;
      if (this->engine->getTensorDataType(kOutputTensorName) !=
          nvinfer1::DataType::kFLOAT)
      {
        this->ne_logger.log(nvinfer1::ILogger::Severity::kERROR,
                            "Only FP32 TensorRT output is supported");
        return false;
      }
    }
  }
  if (this->inputIndex == -1 || this->outputIndex == -1)
  {
    this->ne_logger.log(nvinfer1::ILogger::Severity::kERROR,
                        "Uncorrect Input/Output tensor name");
    uninitmodel();
    return false;
  }
  const size_t input_element_size = input_is_half_ ? sizeof(uint16_t) : sizeof(float);
  CHECK(cudaMalloc(&buffer[inputIndex],
                   batch_size * this->input_dim.d[1] * this->input_dim.d[2] *
                       this->input_dim.d[3] * input_element_size));
  CHECK(cudaMalloc(&buffer[outputIndex],
                   batch_size * this->output_size * sizeof(float)));
  // 原图是 uint8 BGR；收到实际帧后再按需分配并复用图像缓冲区。
  this->output = (float*)malloc(batch_size * this->output_size * sizeof(float));
  this->_is_inited = true;
  return true;
}

void NeCudaInfer::uninitmodel()
{
  this->_is_inited = false;
  delete this->context;
  delete this->engine;
  delete this->run_time;
  context = nullptr;
  engine = nullptr;
  run_time = nullptr;
  if (image_device) cudaFree(image_device);
  if (image_host) cudaFreeHost(image_host);
  image_device = nullptr;
  image_host = nullptr;
  image_capacity_bytes_ = 0;
  for (auto& ptr : buffer)
  {
    if (ptr) cudaFree(ptr);
    ptr = nullptr;
  }
  std::free(output);
  output = nullptr;
}

bool NeCudaInfer::ensureImageCapacity(size_t bytes)
{
  if (bytes <= image_capacity_bytes_)
    return true;

  // 上一轮推理已同步完成，扩容前释放旧缓冲区，避免双份内存峰值。
  if (image_device) CHECK(cudaFree(image_device));
  if (image_host) CHECK(cudaFreeHost(image_host));
  image_device = nullptr;
  image_host = nullptr;
  image_capacity_bytes_ = 0;

  auto status = cudaMallocHost(reinterpret_cast<void**>(&image_host), bytes);
  const char* allocation = "cudaMallocHost";
  if (status == cudaSuccess)
  {
    allocation = "cudaMalloc";
    status = cudaMalloc(reinterpret_cast<void**>(&image_device), bytes);
  }
  if (status != cudaSuccess)
  {
    std::cerr << allocation << " for BGR image failed: requested " << bytes
              << " bytes, " << cudaGetErrorString(status) << std::endl;
    if (image_host) cudaFreeHost(image_host);
    image_host = nullptr;
    image_device = nullptr;
    return false;
  }
  image_capacity_bytes_ = bytes;
  return true;
}
std::vector<std::vector<Object>>
NeCudaInfer::dointerfence(std::vector<cv::Mat>& frames,
                          float                 nms_thresold,
                          float                 conf_thresold)
{
  if (!this->_is_inited)
  {
    this->ne_logger.log(nvinfer1::ILogger::Severity::kERROR, "Module not inited !");
    return {};
  }
  if (frames.size() == 0 || int(frames.size()) > this->input_dim.d[0])
  {
    this->ne_logger.log(nvinfer1::ILogger::Severity::kWARNING, "Invalid frames size");
    return {};
  }
  size_t max_image_bytes = 0;
  for (const auto& img : frames)
  {
    if (img.empty() || img.type() != CV_8UC3)
    {
      this->ne_logger.log(nvinfer1::ILogger::Severity::kERROR,
                          "Expected non-empty CV_8UC3 BGR image");
      return {};
    }
    max_image_bytes = std::max(max_image_bytes, img.total() * img.elemSize());
  }
  if (!ensureImageCapacity(max_image_bytes))
    return {};
  std::vector<std::vector<Object>> batch_res(frames.size());
  cudaStream_t                     stream = nullptr;
  CHECK(cudaStreamCreate(&stream));
  auto* buffer_idx = static_cast<uint8_t*>(buffer[this->inputIndex]);
  const size_t input_element_size = input_is_half_ ? sizeof(uint16_t) : sizeof(float);
  for (size_t b = 0; b < frames.size(); ++b)
  {
    cv::Mat& img = frames[b];
    if (img.empty())
      continue;
    if (b > 0) CHECK(cudaStreamSynchronize(stream));
    size_t size_image = img.total() * img.elemSize();
    size_t size_image_dst = this->input_dim.d[3] * this->input_dim.d[2] * 3;
    if (img.isContinuous())
      memcpy(image_host, img.data, size_image);
    else
    {
      const size_t row_bytes = static_cast<size_t>(img.cols) * img.elemSize();
      for (int row = 0; row < img.rows; ++row)
        memcpy(image_host + row * row_bytes, img.ptr(row), row_bytes);
    }
    CHECK(cudaMemcpyAsync(
        image_device, image_host, size_image, cudaMemcpyHostToDevice, stream));
    preprocess_kernel_img(image_device,
                          img.cols,
                          img.rows,
                          buffer_idx,
                          this->input_dim.d[3],
                          this->input_dim.d[2],
                          stream,
                          input_is_half_);
    CHECK(cudaGetLastError());
    buffer_idx += size_image_dst * input_element_size;
  }
  this->context->setOptimizationProfileAsync(0, stream);
  this->context->setTensorAddress(kInputTensorName,
                                  this->buffer[this->inputIndex]);
  this->context->setTensorAddress(kOutputTensorName,
                                  this->buffer[this->outputIndex]);

  bool success = this->context->enqueueV3(stream);
  if (!success)
  {
    this->ne_logger.log(nvinfer1::ILogger::Severity::kERROR, "DoInference failed");
    CHECK(cudaStreamDestroy(stream));
    return {};
  }
  CHECK(cudaMemcpyAsync(this->output,
                        buffer[this->outputIndex],
                        frames.size() * this->output_size * sizeof(float),
                        cudaMemcpyDeviceToHost,
                        stream));
  CHECK(cudaStreamSynchronize(stream));
  CHECK(cudaStreamDestroy(stream));
  this->postprocess(batch_res, frames, conf_thresold, nms_thresold);
  return batch_res;
}
void NeCudaInfer::postprocess(std::vector<std::vector<Object>>& batch_res,
                              std::vector<cv::Mat>&             frames,
                              float&                            conf_threshold,
                              float&                            nms_threshold)
{
  for (int b = 0; b < int(frames.size()); ++b)
  {
    auto& res = batch_res[b];
    this->decoder(res,
                  frames[b],
                  &this->output[b * this->output_size],
                  conf_threshold,
                  nms_threshold);
  }
}

void NeCudaInfer::decoder(std::vector<Object>& res,
                          cv::Mat&             frame,
                          float*               pdata,
                          float&               conf_thresold,
                          float&               nms_thresold)
{
  res.clear();
  std::vector<cv::Rect> boxes;
  std::vector<Object>   tmp_objects;
  std::vector<int>      class_ids;
  std::vector<float>    class_scores;
  std::vector<float>    confidences;
  if (!frame.data || pdata == nullptr)
  {
    return;
  }
  if (this->output_dim.nbDims < 3 || this->output_dim.d[2] < 22)
  {
    return;
  }

  const int num_boxes = this->output_dim.d[1];
  const int elem = this->output_dim.d[2];
  cv::Mat   output_buffer(num_boxes, elem, CV_32F, pdata);
  for (int i = 0; i < output_buffer.rows; i++)
  {
    float confidence = output_buffer.at<float>(i, 8);
    confidence = sigmoid(confidence);
    if (confidence < conf_thresold)
    {
      continue;
    }
    cv::Mat   color_scores = output_buffer.row(i).colRange(9, 13);
    cv::Mat   class_scores = output_buffer.row(i).colRange(13, 22);
    cv::Point class_id, color_id;
    int       _class_id, _color_id;
    double    score_color, score_num;
    cv::minMaxLoc(class_scores,
                  NULL,
                  &score_num,
                  NULL,
                  &class_id); // 类别分数的最大值以及位置
    cv::minMaxLoc(color_scores,
                  NULL,
                  &score_color,
                  NULL,
                  &color_id); // 颜色分数的最大值以及其位置
    if (color_id.x == 2 || color_id.x == 3) // 保留红蓝
    {
      continue;
    }
    _class_id = class_id.x;
    _color_id = color_id.x;
    Object obj;
    obj.prob = confidence;
    obj.color = _color_id;
    obj.label = _class_id;
    obj.landmarks[0] = output_buffer.at<float>(i, 0);
    obj.landmarks[1] = output_buffer.at<float>(i, 1);
    obj.landmarks[2] = output_buffer.at<float>(i, 2);
    obj.landmarks[3] = output_buffer.at<float>(i, 3);
    obj.landmarks[4] = output_buffer.at<float>(i, 4);
    obj.landmarks[5] = output_buffer.at<float>(i, 5);
    obj.landmarks[6] = output_buffer.at<float>(i, 6);
    obj.landmarks[7] = output_buffer.at<float>(i, 7);
    obj.length = cv::norm(cv::Point2f(obj.landmarks[0] - obj.landmarks[6]) -
                          cv::Point2f(obj.landmarks[1] - obj.landmarks[7]));
    obj.width = cv::norm(cv::Point2f(obj.landmarks[0] - obj.landmarks[2]) -
                         cv::Point2f(obj.landmarks[1] - obj.landmarks[3]));
    obj.ratio = obj.length / obj.width;

    std::vector<cv::Point2f> points;
    points.push_back(cv::Point2f(obj.landmarks[0], obj.landmarks[1]));
    points.push_back(cv::Point2f(obj.landmarks[6], obj.landmarks[7]));
    points.push_back(cv::Point2f(obj.landmarks[4], obj.landmarks[5]));
    points.push_back(cv::Point2f(obj.landmarks[2], obj.landmarks[3]));

    float min_x = points[0].x;
    float max_x = points[0].x;
    float min_y = points[0].y;
    float max_y = points[0].y;

    for (size_t i = 1; i < points.size(); i++)
    {
      if (points[i].x < min_x)
        min_x = points[i].x;
      if (points[i].x > max_x)
        max_x = points[i].x;
      if (points[i].y < min_y)
        min_y = points[i].y;
      if (points[i].y > max_y)
        max_y = points[i].y;
    }
    cv::Rect rect(min_x, min_y, max_x - min_x, max_y - min_y);
    obj.rect = rect;
    res.push_back(obj);
    boxes.push_back(rect);
    confidences.push_back(score_num);
  }
  std::vector<int> indices;
  cv::dnn::NMSBoxes(boxes, confidences, conf_thresold, nms_thresold, indices);
  for (int valid_index : indices)
  {
    if (valid_index >= 0 && static_cast<size_t>(valid_index) < res.size())
    {
      tmp_objects.push_back(res[valid_index]);
    }
  }
  res.swap(tmp_objects);
  return;
}

// 别管，debug用的
int NeCudaInfer::get_width() { return this->input_dim.d[3]; }

int NeCudaInfer::get_height() { return this->input_dim.d[2]; }
} // namespace backend
} // namespace ne_vision
