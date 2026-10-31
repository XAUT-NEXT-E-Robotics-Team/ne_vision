///////////////////////////////////////////////////////////
//                                                       //
//                        .                 .:-:         //
//                       :-:              :-::           //
//                      -----          .:---.            //
//                    .-------.     .:-----:             //
//                   :---------. .:-------.              //
//                  :--------------------.               //
//                ---------------------                  //
//               .-------:. :---------:                  //
//              :-----:.     .-------.                   //
//             .:---:         .-----.                    //
//            .:-:.             :-:                      //
//          .-:.                 .                       //
//         .:                                            //
//                                                       //
//    ███╗   ██╗███████╗██╗  ██╗████████╗    ███████╗    //
//    ████╗  ██║██╔════╝╚██╗██╔╝╚══██╔══╝    ██╔════╝    //
//    ██╔██╗ ██║█████╗   ╚███╔╝    ██║       █████╗      //
//    ██║╚██╗██║██╔══╝   ██╔██╗    ██║       ██╔══╝      //
//    ██║ ╚████║███████╗██╔╝ ██╗   ██║       ███████╗    //
//    ╚═╝  ╚═══╝╚══════╝╚═╝  ╚═╝   ╚═╝       ╚══════╝    //
//                                                       //
///////////////////////////////////////////////////////////
//                                                       //
// Copyright (c) 2026 XAUT NEXT-E. All Rights Reserved.  //
// Author: ziyedeyuu@163.com (Zhaoyu Chen)               //
// License: GPL License                                  //
//                                                       //
///////////////////////////////////////////////////////////

// Description:
// 全深度学习方案，四点模型，trt后端
// BY: NJQ

#include "ne_detector_adl_trt.hpp"

#include <memory>

#include "opencv2/opencv.hpp"

#include "ne_vision/utils/ne_log.hpp"
#include "ne_vision/utils/ne_param.hpp"
#include "ne_vision/utils/ne_debug.hpp"

#define MODEL_ROW 640.0f
#define MODEL_COL 640.0f

namespace ne_vision
{

std::unique_ptr<NeDetectorBackend> CreateDetectorBackend()
{
  return std::make_unique<backend::NeDetectorAdlTrt>();
}

namespace backend
{

NeDetectorAdlTrt::NeDetectorAdlTrt()
{
  // 初始化labels
  labels_to_str_ = {"7", "1", "2", "3", "4", "5", "outpost", "ignore", "base"};

  // 初始化 TensorRT 推理器。
  std::string model_path_str =
      NV_PARAM["auto_aim"]["detector"]["adl"]["model_path"].as<std::string>(
          "model/0526");

  std::string model_engine = model_path_str + ".engine";
  infer_uptr_ = std::make_unique<NeCudaInfer>();
  if (!infer_uptr_->initModule(model_engine, 1, 22))
  {
    NV_ERROR("TensorRT model not found or failed to initialize: {}",
             model_engine);
    abort(); // 终止程序。
    return;
  }
  NV_INFO("Using TensorRT backend for detector.");
}

bool NeDetectorAdlTrt::Detect(const cv::Mat&          img,
                              char                    our_color,
                              NeDetectorBackendRes_t& res)
{
  res.Clear();

  NV_ASSERT(infer_uptr_ != nullptr &&
            "TensorRT inference module is not initialized.");
  if (img.empty() || img.type() != CV_8UC3)
  {
    NV_ERROR("Input image is empty or not of type CV_8UC3.");
    return false;
  }

  const size_t width = img.cols;
  const size_t height = img.rows;

  std::vector<cv::Mat> batch;
  batch.push_back(img);
  float conf_thresold = 0.65;
  float nms_thresold = 0.45;
  auto  cu_results =
      infer_uptr_->dointerfence(batch, nms_thresold, conf_thresold);
  if (cu_results.empty())
  {
    return false; // 推理失败。
  }
  if (cu_results[0].empty())
  {
    return true; // 推理成功，本帧没有装甲板，发布空结果。
  }
  const auto& tmp_results = cu_results[0];
  cv::Mat     vis = img.clone();
  const float scale = std::min(MODEL_ROW / width, MODEL_COL / height);
  const float pad_x = (MODEL_ROW - width * scale) * 0.5f;
  const float pad_y = (MODEL_COL - height * scale) * 0.5f;
  auto        unletterbox = [&](float& x, float& y) {
    x = (x - pad_x) / scale;
    y = (y - pad_y) / scale;
    x = std::clamp(x, 0.0f, static_cast<float>(width - 1));
    y = std::clamp(y, 0.0f, static_cast<float>(height - 1));
  };

  for (auto& tmp : tmp_results)
  {
    float pts[8];
    for (int i = 0; i < 8; ++i)
      pts[i] = tmp.landmarks[i];
    for (int i = 0; i < 4; ++i)
      unletterbox(pts[i * 2], pts[i * 2 + 1]);

    std::string armor_label = labels_to_str_[tmp.label];
    if (armor_label == "ignore")
      continue;

    // TODO: 这里可能有bug，N的合法性处理
    char armor_color;
    switch (tmp.color)
    {
    case 1: armor_color = 'R'; break;
    case 0: armor_color = 'B'; break;
    default: armor_color = 'N'; break;
    } // 3

    res.armors.emplace_back(NeDetectorBackendRes_t::Armor_t{
        {(pts[0] + pts[2] + pts[4] + pts[6]) / 4.0,
         (pts[1] + pts[3] + pts[5] + pts[7]) / 4.0},
        {pts[0], pts[1]},
        {pts[2], pts[3]},
        {pts[6], pts[7]},
        {pts[4], pts[5]},
        armor_label,
        armor_color});
  }

  return true;
}

} // namespace backend
} // namespace ne_vision
