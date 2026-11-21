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
// 全深度学习方案，四点模型，RKNN 后端（RK3576 NPU）。
// 模型在 3 个检测头处切开，解码、NMS 在 CPU 上用 FP32 完成（ne_rknn_decode.hpp）。
// 模型转换见 tools/rknn/convert.py。

#pragma once

#include "ne_vision/backends/ne_detector_backend.hpp"

#include <array>
#include <vector>

#include "rknn_api.h"

#include "ne_rknn_decode.hpp"

namespace ne_vision
{
namespace backend
{

class NeDetectorAdlRknn final : public NeDetectorBackend
{
public:
  // 失败时抛 std::runtime_error（NeDetector 会捕获）
  NeDetectorAdlRknn();
  ~NeDetectorAdlRknn() override;

  NeDetectorAdlRknn(const NeDetectorAdlRknn&) = delete;
  NeDetectorAdlRknn& operator=(const NeDetectorAdlRknn&) = delete;

  bool Detect(const cv::Mat&          img,
              char                    our_color,
              NeDetectorBackendRes_t& res) override;

  std::string GetName() const override { return "ADL RKNN Detector"; }

private:
  void Init();
  void Release();
  void PrepareInputLayout(int src_w, int src_h);

  rknn_context     ctx_ = 0;
  rknn_tensor_mem* input_mem_ = nullptr;
  rknn_tensor_attr input_attr_{};

  // 模型第 i 个输出对应检测头 output_head_[i]（0/1/2 = stride 8/16/32）
  std::array<int, rknn_post::kNumHeads>                     output_head_{};
  std::array<std::vector<float>, rknn_post::kNumHeads>      head_bufs_;
  std::array<rknn_post::HeadTensor_t, rknn_post::kNumHeads> heads_{};

  cv::Mat                input_view_; // 640x640 RGB，直接指向 input_mem_，行跨度 w_stride
  cv::Mat                input_roi_;  // input_view_ 中间放图像的区域
  cv::Mat                resized_;
  cv::Size               src_size_;
  rknn_post::Letterbox_t lb_;

  std::vector<rknn_post::Candidate_t> scratch_;

  float conf_threshold_ = 0.65f;
  float nms_threshold_ = 0.45f;
};

} // namespace backend
} // namespace ne_vision
