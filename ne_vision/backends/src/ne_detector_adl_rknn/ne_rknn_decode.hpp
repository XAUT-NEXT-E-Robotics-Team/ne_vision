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
// RKNN 后端的纯 CPU 后处理：检测头解码、NMS、letterbox 还原。
// 不依赖 RKNN 运行时，可以脱离 NPU 单独测试（见 test/ne_rknn_decode_test.cpp）。
//
// 模型在 3 个检测头（/m/model.24/m.{0,1,2}/Conv）处切开，每个头逻辑上是 1x66xHxW，
// 内存布局可以是 NCHW float（rknn_outputs_get want_float）或 NPU 原生 NC1HWC2 fp16（零拷贝输出），
// 见 HeadTensor_t。输入不要求正方形（640x640 或 640x480 等，H、W 都是 32 的倍数）。
// 66 = 3 个锚框 x 22 通道，通道号 c = a*22+k：
//   k=0..7  4 个角点 (x,y)，顺序 LT, LB, RB, RT，需要解码：raw*anchor_w/h + grid*stride
//   k=8     obj logit；k=9..12 颜色 logit；k=13..21 类别 logit（网络里没有 sigmoid）
// 后处理逻辑与 NX 上验证过的 TRT 后端（ne_cu_infer.cpp 的 decoder）一致；
// Python 对照实现在 tools/rknn/ne_rknn_common.py，两边要同步修改。

#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "ne_vision/backends/ne_detector_backend.hpp"

namespace ne_vision
{
namespace backend
{
namespace rknn_post
{

inline constexpr int kInputSize = 640;
inline constexpr int kPadValue = 128;
inline constexpr int kNumAnchors = 3;
inline constexpr int kRowChannels = 22;
inline constexpr int kHeadChannels = kNumAnchors * kRowChannels; // 66
inline constexpr int kNumHeads = 3;

struct HeadSpec_t
{
  int                  stride;
  std::array<float, 6> anchors; // w0,h0,w1,h1,w2,h2
};

// 与 ONNX 里 /m/model.24 的常数一致（tools/rknn/convert.py 会核对）
inline constexpr std::array<HeadSpec_t, kNumHeads> kHeads{{
    {8, {10, 13, 16, 30, 33, 23}},
    {16, {30, 61, 62, 45, 59, 119}},
    {32, {116, 90, 156, 198, 373, 326}},
}};

inline constexpr std::array<const char*, 9> kLabels{
    "7", "1", "2", "3", "4", "5", "outpost", "ignore", "base"};
inline constexpr int kIgnoreLabel = 7;

// 一个检测头的 NCHW float 数据（1x66xHxW，连续存放）
// 检测头张量的内存布局
enum class HeadLayout
{
  kNchwF32,    // float，偏移 c*H*W + y*W + x
  kNc1hwc2F16, // fp16（IEEE half），偏移 ((c/c2)*H*W + y*W + x)*c2 + c%c2，RKNN 原生输出
};

struct HeadTensor_t
{
  const void* data = nullptr;
  int         h = 0;
  int         w = 0;
  HeadLayout  layout = HeadLayout::kNchwF32;
  int         c2 = 1; // 仅 kNc1hwc2F16 使用
};

// 解码后的候选框，坐标在 640x640 输入坐标系
struct Candidate_t
{
  std::array<float, 8> pts;       // LT, LB, RB, RT 的 (x,y)
  float                obj_logit; // 置信度 logit
  float                cls_logit; // 最大类别的原始 logit（NMS 分数）
  int                  color;     // 颜色 argmax：0 B，1 R
  int                  cls;       // 类别 argmax，下标见 kLabels
};

struct Letterbox_t
{
  double scale = 1.0;
  int    resized_w = 0;
  int    resized_h = 0;
  int    pad_x = 0;
  int    pad_y = 0;
};

// 等比缩放到 640x640 内，居中，整数补边
// 等比缩放到 dst_w x dst_h 并居中补边（默认 640x640）
Letterbox_t ComputeLetterbox(int src_w,
                             int src_h,
                             int dst_w = kInputSize,
                             int dst_h = kInputSize);

// sigmoid(x) >= conf  <=>  x >= log(conf / (1 - conf))
float ObjLogitThreshold(float conf);

// 解码 3 个检测头，丢掉 obj logit 低于阈值或颜色 argmax 为 2/3 的位置。
// 遍历顺序与原 ONNX output 的行顺序一致（head, anchor, y, x），保证 NMS 平分时结果相同。
void DecodeHeads(const std::array<HeadTensor_t, kNumHeads>& heads,
                 float                                      obj_logit_threshold,
                 std::vector<Candidate_t>&                  out);

// cv::dnn::NMSBoxes，框为 4 个角点的外接矩形（与 TRT 一样截断成 int）。
// 注意：沿用 TRT 写法，分数是最大类别的原始 logit 而不是概率，并且和 conf (0.65)
// 比较——这是一个潜在 bug（logit 和概率不可比），为了能和 TRT 逐帧对比暂时保持一致。
std::vector<Candidate_t> Nms(const std::vector<Candidate_t>& cands,
                             float                           score_threshold,
                             float                           nms_threshold);

// 还原到原图坐标并 clamp，丢掉 "ignore"，写入 res（不清空 res）。
void ToArmors(const std::vector<Candidate_t>& dets,
              const Letterbox_t&              lb,
              int                             src_w,
              int                             src_h,
              NeDetectorBackendRes_t&         res);

// DecodeHeads -> Nms -> ToArmors。scratch 用于复用内存，可传空 vector。
void Postprocess(const std::array<HeadTensor_t, kNumHeads>& heads,
                 const Letterbox_t&                         lb,
                 int                                        src_w,
                 int                                        src_h,
                 float                                      conf_threshold,
                 float                                      nms_threshold,
                 std::vector<Candidate_t>&                  scratch,
                 NeDetectorBackendRes_t&                    res);

} // namespace rknn_post
} // namespace backend
} // namespace ne_vision
