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
// RKNN 后端的纯 CPU 后处理实现，见 ne_rknn_decode.hpp。

#include "ne_rknn_decode.hpp"

#include <algorithm>
#include <cmath>

#include "opencv2/core.hpp"
#include "opencv2/dnn.hpp"

namespace ne_vision
{
namespace backend
{
namespace rknn_post
{

Letterbox_t ComputeLetterbox(int src_w, int src_h, int dst_w, int dst_h)
{
  Letterbox_t lb;
  lb.scale = std::min(static_cast<double>(dst_w) / src_w,
                      static_cast<double>(dst_h) / src_h);
  lb.resized_w =
      std::min(dst_w, static_cast<int>(std::floor(src_w * lb.scale + 0.5)));
  lb.resized_h =
      std::min(dst_h, static_cast<int>(std::floor(src_h * lb.scale + 0.5)));
  lb.pad_x = (dst_w - lb.resized_w) / 2;
  lb.pad_y = (dst_h - lb.resized_h) / 2;
  return lb;
}

float ObjLogitThreshold(float conf)
{
  return static_cast<float>(std::log(static_cast<double>(conf) / (1.0 - conf)));
}

namespace
{

// 按布局取第 c 个通道、位置 off (= y*W + x) 的值
struct NchwF32
{
  const float* p;
  int          hw;
  float        operator()(int c, int off) const { return p[c * hw + off]; }
};

struct Nc1hwc2F16
{
  const cv::float16_t* p;
  int                  hw;
  int                  c2;
  float                operator()(int c, int off) const
  {
    return static_cast<float>(p[((c / c2) * hw + off) * c2 + c % c2]);
  }
};

template <typename Get>
void DecodeHead(const HeadSpec_t&         spec,
                int                       h,
                int                       w,
                const Get&                get,
                float                     obj_logit_threshold,
                std::vector<Candidate_t>& out)
{
  for (int a = 0; a < kNumAnchors; ++a)
  {
    const int   c0 = a * kRowChannels;
    const float aw = spec.anchors[a * 2];
    const float ah = spec.anchors[a * 2 + 1];
    for (int y = 0; y < h; ++y)
    {
      for (int x = 0; x < w; ++x)
      {
        const int off = y * w + x;
        auto      at = [&](int k) { return get(c0 + k, off); };

        const float obj = at(8);
        if (!(obj >= obj_logit_threshold)) // NaN 也丢掉
          continue;

        // argmax 取第一个最大值，与 cv::minMaxLoc 相同
        int color = 0;
        for (int k = 1; k < 4; ++k)
          if (at(9 + k) > at(9 + color))
            color = k;
        if (color == 2 || color == 3) // 只保留红蓝
          continue;

        int cls = 0;
        for (int k = 1; k < 9; ++k)
          if (at(13 + k) > at(13 + cls))
            cls = k;

        Candidate_t c;
        const float gx = static_cast<float>(x * spec.stride);
        const float gy = static_cast<float>(y * spec.stride);
        for (int k = 0; k < 8; k += 2)
        {
          c.pts[k] = at(k) * aw + gx;
          c.pts[k + 1] = at(k + 1) * ah + gy;
        }
        c.obj_logit = obj;
        c.cls_logit = at(13 + cls);
        c.color = color;
        c.cls = cls;
        out.push_back(c);
      }
    }
  }
}

} // namespace

void DecodeHeads(const std::array<HeadTensor_t, kNumHeads>& heads,
                 float                                      obj_logit_threshold,
                 std::vector<Candidate_t>&                  out)
{
  out.clear();
  for (int hi = 0; hi < kNumHeads; ++hi)
  {
    const HeadTensor_t& t = heads[hi];
    const int           hw = t.h * t.w;
    if (t.layout == HeadLayout::kNc1hwc2F16)
      DecodeHead(kHeads[hi], t.h, t.w,
                 Nc1hwc2F16{static_cast<const cv::float16_t*>(t.data), hw, t.c2},
                 obj_logit_threshold, out);
    else
      DecodeHead(kHeads[hi], t.h, t.w,
                 NchwF32{static_cast<const float*>(t.data), hw},
                 obj_logit_threshold, out);
  }
}

std::vector<Candidate_t> Nms(const std::vector<Candidate_t>& cands,
                             float                           score_threshold,
                             float                           nms_threshold)
{
  std::vector<cv::Rect> boxes;
  std::vector<float>    scores;
  boxes.reserve(cands.size());
  scores.reserve(cands.size());
  for (const auto& c : cands)
  {
    float min_x = c.pts[0], max_x = c.pts[0];
    float min_y = c.pts[1], max_y = c.pts[1];
    for (int i = 2; i < 8; i += 2)
    {
      min_x = std::min(min_x, c.pts[i]);
      max_x = std::max(max_x, c.pts[i]);
      min_y = std::min(min_y, c.pts[i + 1]);
      max_y = std::max(max_y, c.pts[i + 1]);
    }
    // 与 TRT 相同：浮点直接截断成 int
    boxes.emplace_back(static_cast<int>(min_x),
                       static_cast<int>(min_y),
                       static_cast<int>(max_x - min_x),
                       static_cast<int>(max_y - min_y));
    // 潜在 bug（与 TRT 保持一致，方便对比）：用最大类别的原始 logit 当 NMS 分数，
    // NMSBoxes 还会把它和 score_threshold (0.65，概率) 比较，logit < 0.65 的框会被丢掉。
    scores.push_back(c.cls_logit);
  }

  std::vector<int> indices;
  if (!boxes.empty())
    cv::dnn::NMSBoxes(boxes, scores, score_threshold, nms_threshold, indices);

  std::vector<Candidate_t> kept;
  kept.reserve(indices.size());
  for (int idx : indices)
    if (idx >= 0 && static_cast<size_t>(idx) < cands.size())
      kept.push_back(cands[idx]);
  return kept;
}

void ToArmors(const std::vector<Candidate_t>& dets,
              const Letterbox_t&              lb,
              int                             src_w,
              int                             src_h,
              NeDetectorBackendRes_t&         res)
{
  const double max_x = static_cast<double>(src_w - 1);
  const double max_y = static_cast<double>(src_h - 1);
  for (const auto& d : dets)
  {
    if (d.cls == kIgnoreLabel)
      continue;

    double p[8];
    for (int i = 0; i < 8; i += 2)
    {
      p[i] = std::clamp((d.pts[i] - lb.pad_x) / lb.scale, 0.0, max_x);
      p[i + 1] = std::clamp((d.pts[i + 1] - lb.pad_y) / lb.scale, 0.0, max_y);
    }

    char color;
    switch (d.color)
    {
    case 1: color = 'R'; break;
    case 0: color = 'B'; break;
    default: color = 'N'; break; // DecodeHeads 已过滤 2/3，不会走到这里
    }

    NeDetectorBackendRes_t::Armor_t armor;
    armor.center = {(p[0] + p[2] + p[4] + p[6]) / 4.0,
                    (p[1] + p[3] + p[5] + p[7]) / 4.0};
    armor.LT = {p[0], p[1]};
    armor.LB = {p[2], p[3]};
    armor.RB = {p[4], p[5]};
    armor.RT = {p[6], p[7]};
    armor.armor_id = kLabels[d.cls];
    armor.armor_color = color;
    res.armors.push_back(std::move(armor));
  }
}

void Postprocess(const std::array<HeadTensor_t, kNumHeads>& heads,
                 const Letterbox_t&                         lb,
                 int                                        src_w,
                 int                                        src_h,
                 float                                      conf_threshold,
                 float                                      nms_threshold,
                 std::vector<Candidate_t>&                  scratch,
                 NeDetectorBackendRes_t&                    res)
{
  DecodeHeads(heads, ObjLogitThreshold(conf_threshold), scratch);
  const auto dets = Nms(scratch, conf_threshold, nms_threshold);
  ToArmors(dets, lb, src_w, src_h, res);
}

} // namespace rknn_post
} // namespace backend
} // namespace ne_vision
