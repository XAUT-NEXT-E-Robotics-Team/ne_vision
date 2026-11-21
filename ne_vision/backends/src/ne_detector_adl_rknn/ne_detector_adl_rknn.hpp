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
//
// 每帧流程（括号里是 RK3576、1440x1080 输入时的大致耗时）：
//   预处理：letterbox 缩放 + BGR->RGB，直接写进 NPU 输入内存（零拷贝）。
//           默认 OpenCV（~3.4 ms，8 线程；只用 4 个大核时 ~2.9 ms）。
//           可选 RGA 硬件（rknn.preprocess: rga）：CPU 占用低，但每帧要注册源图，
//           实测 ~4.7 ms，且角点和 OpenCV 约差 0.4 px（原图像素）。
//   推理  ：rknn_run。
//   输出  ：NPU 原生 NC1HWC2 fp16 零拷贝输出（~0.1 ms），直接在原生布局上解码；
//           模型输出不是 fp16 时回退 rknn_outputs_get(want_float)（~1.8 ms）。
// 输入尺寸从模型读取，支持 640x640 和 640x480 等非正方形输入。

#pragma once

#include "ne_vision/backends/ne_detector_backend.hpp"

#include <array>
#include <string>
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
  // 最近一次 Detect 的分段耗时（ms），供性能测试使用
  struct StageTimes_t
  {
    double preprocess = 0;
    double run = 0;
    double outputs = 0; // 零拷贝：mem_sync；回退路径：rknn_outputs_get
    double postprocess = 0;
  };

  // 失败时抛 std::runtime_error（NeDetector 会捕获）
  NeDetectorAdlRknn();
  ~NeDetectorAdlRknn() override;

  NeDetectorAdlRknn(const NeDetectorAdlRknn&) = delete;
  NeDetectorAdlRknn& operator=(const NeDetectorAdlRknn&) = delete;

  bool Detect(const cv::Mat&          img,
              char                    our_color,
              NeDetectorBackendRes_t& res) override;

  std::string GetName() const override { return "ADL RKNN Detector"; }

  const StageTimes_t& LastStageTimes() const { return times_; }
  bool                UsingRga() const { return use_rga_; }
  bool                UsingZeroCopyOutput() const { return zero_copy_out_; }
  cv::Size            InputSize() const { return {in_w_, in_h_}; }

private:
  void Init();
  void InitOutputs(uint32_t n_output);
  void Release();
  void PrepareInputLayout(int src_w, int src_h);
  bool PreprocessRga(const cv::Mat& img);
  void PreprocessOpenCv(const cv::Mat& img);
  bool FetchOutputs(rknn_output (&outs)[rknn_post::kNumHeads]);

  rknn_context     ctx_ = 0;
  rknn_tensor_mem* input_mem_ = nullptr;
  rknn_tensor_attr input_attr_{};
  int              in_w_ = rknn_post::kInputSize;
  int              in_h_ = rknn_post::kInputSize;
  int              in_w_stride_ = rknn_post::kInputSize; // 输入内存每行像素数

  // 模型第 i 个输出对应检测头 output_head_[i]（0/1/2 = stride 8/16/32）
  std::array<int, rknn_post::kNumHeads>                     output_head_{};
  std::array<rknn_post::HeadTensor_t, rknn_post::kNumHeads> heads_{};
  // 零拷贝输出（NC1HWC2 fp16）
  bool                                                      zero_copy_out_ = false;
  std::array<rknn_tensor_mem*, rknn_post::kNumHeads>        output_mems_{};
  // 回退路径：rknn_outputs_get(want_float) 写入的 NCHW float
  std::array<std::vector<float>, rknn_post::kNumHeads>      head_bufs_;

  cv::Mat                input_view_; // in_h_ x in_w_ RGB，直接指向 input_mem_，行跨度 w_stride
  cv::Mat                input_roi_;  // input_view_ 中间放图像的区域
  cv::Mat                resized_;
  cv::Size               src_size_;
  rknn_post::Letterbox_t lb_;

  // RGA（rga_buffer_handle_t 就是 int，这里不包含 RGA 头文件）
  bool use_rga_ = false;
  int  rga_dst_handle_ = 0;
  int  rga_failures_ = 0;

  std::vector<rknn_post::Candidate_t> scratch_;
  StageTimes_t                        times_;

  float conf_threshold_ = 0.65f;
  float nms_threshold_ = 0.45f;
};

} // namespace backend
} // namespace ne_vision
