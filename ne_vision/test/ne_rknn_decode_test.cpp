// RKNN 后端纯 CPU 后处理测试（不需要 NPU）。
// 构造检测头张量，检查解码公式、阈值、颜色/ignore 过滤、NMS 和 letterbox 还原。

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <vector>

#include "ne_rknn_decode.hpp"

namespace rp = ne_vision::backend::rknn_post;

namespace
{

// 3 个 1x66xHxW 检测头，默认全部为很低的 logit（不会通过阈值）
struct Heads
{
  std::array<std::vector<float>, rp::kNumHeads> buf;
  std::array<rp::HeadTensor_t, rp::kNumHeads>   view;

  explicit Heads(int in_w = rp::kInputSize, int in_h = rp::kInputSize)
  {
    for (int h = 0; h < rp::kNumHeads; ++h)
    {
      const int gh = in_h / rp::kHeads[h].stride;
      const int gw = in_w / rp::kHeads[h].stride;
      buf[h].assign(static_cast<size_t>(rp::kHeadChannels) * gh * gw, -10.0f);
      view[h] = {buf[h].data(), gh, gw};
    }
  }

  float& At(int head, int a, int k, int y, int x)
  {
    const auto& t = view[head];
    return buf[head][(static_cast<size_t>(a) * rp::kRowChannels + k) * t.h * t.w +
                     y * t.w + x];
  }

  // 在 (head, a, y, x) 放一个目标：raw 角点、obj、颜色、类别
  void Put(int head, int a, int y, int x, const std::array<float, 8>& raw,
           float obj, int color, int cls, float cls_logit = 5.0f)
  {
    for (int k = 0; k < 8; ++k)
      At(head, a, k, y, x) = raw[k];
    At(head, a, 8, y, x) = obj;
    for (int k = 0; k < 4; ++k)
      At(head, a, 9 + k, y, x) = k == color ? 3.0f : -3.0f;
    for (int k = 0; k < 9; ++k)
      At(head, a, 13 + k, y, x) = k == cls ? cls_logit : -3.0f;
  }
};

} // namespace

TEST(RknnDecode, LetterboxMatchesTrt)
{
  const auto lb = rp::ComputeLetterbox(1440, 1080);
  EXPECT_NEAR(lb.scale, 640.0 / 1440.0, 1e-12);
  EXPECT_EQ(lb.resized_w, 640);
  EXPECT_EQ(lb.resized_h, 480);
  EXPECT_EQ(lb.pad_x, 0);
  EXPECT_EQ(lb.pad_y, 80);

  const auto lb2 = rp::ComputeLetterbox(1280, 720);
  EXPECT_EQ(lb2.resized_h, 360);
  EXPECT_EQ(lb2.pad_y, 140);
}

TEST(RknnDecode, ObjThreshold)
{
  EXPECT_NEAR(rp::ObjLogitThreshold(0.65f), std::log(0.65 / 0.35), 1e-6);
}

TEST(RknnDecode, DecodeFormula)
{
  Heads h;
  // head 1 (stride 16)，anchor 2 (59x119)，网格 (x=7, y=5)
  const std::array<float, 8> raw{0.1f, -0.2f, 0.3f, 0.4f, -0.5f, 0.6f, 0.7f, -0.8f};
  h.Put(1, 2, 5, 7, raw, 1.0f, 1, 3);

  std::vector<rp::Candidate_t> out;
  rp::DecodeHeads(h.view, rp::ObjLogitThreshold(0.65f), out);
  ASSERT_EQ(out.size(), 1u);
  for (int k = 0; k < 8; k += 2)
  {
    EXPECT_FLOAT_EQ(out[0].pts[k], raw[k] * 59.0f + 7 * 16);         // 没有 0.5
    EXPECT_FLOAT_EQ(out[0].pts[k + 1], raw[k + 1] * 119.0f + 5 * 16);
  }
  EXPECT_EQ(out[0].color, 1);
  EXPECT_EQ(out[0].cls, 3);
  EXPECT_FLOAT_EQ(out[0].obj_logit, 1.0f);
  EXPECT_FLOAT_EQ(out[0].cls_logit, 5.0f);
}

TEST(RknnDecode, ThresholdAndColorFilter)
{
  Heads h;
  const std::array<float, 8> raw{};
  h.Put(0, 0, 1, 1, raw, 0.60f, 0, 0); // sigmoid(0.60)=0.6457 < 0.65
  h.Put(0, 0, 2, 2, raw, 0.62f, 0, 0); // sigmoid(0.62)=0.6502 >= 0.65
  h.Put(0, 0, 3, 3, raw, 2.0f, 2, 0);  // 颜色 2：丢弃
  h.Put(0, 0, 4, 4, raw, 2.0f, 3, 0);  // 颜色 3：丢弃
  std::vector<rp::Candidate_t> out;
  rp::DecodeHeads(h.view, rp::ObjLogitThreshold(0.65f), out);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_FLOAT_EQ(out[0].pts[0], 2 * 8);
}

TEST(RknnDecode, PostprocessEndToEnd)
{
  Heads h;
  // 一个装甲板：在 640 坐标系里 LT(100,200) LB(100,230) RB(160,230) RT(160,200)
  // head 0 (stride 8)，anchor 0 (10x13)，网格 (x=10, y=25) -> 偏移 (80,200)
  auto raw_of = [](float px, float py) {
    return std::array<float, 2>{(px - 80.0f) / 10.0f, (py - 200.0f) / 13.0f};
  };
  std::array<float, 8> raw;
  const float pts[8] = {100, 200, 100, 230, 160, 230, 160, 200};
  for (int i = 0; i < 8; i += 2)
  {
    auto r = raw_of(pts[i], pts[i + 1]);
    raw[i] = r[0];
    raw[i + 1] = r[1];
  }
  h.Put(0, 0, 25, 10, raw, 3.0f, 1, 1, 6.0f);
  // 同一目标的重复框（分数更低），应被 NMS 去掉
  h.Put(0, 1, 25, 10, [&] {
    auto r2 = raw;
    for (int i = 0; i < 8; i += 2)
    {
      r2[i] = (pts[i] + 1 - 80.0f) / 16.0f;
      r2[i + 1] = (pts[i + 1] - 200.0f) / 30.0f;
    }
    return r2;
  }(), 3.0f, 1, 1, 4.0f);
  // "ignore" 类别：NMS 后丢弃
  h.Put(2, 0, 10, 10, std::array<float, 8>{}, 3.0f, 0, rp::kIgnoreLabel, 6.0f);
  // 最大类别 logit 只有 0.5 (< 0.65)：沿用 TRT 写法会在 NMS 中被丢掉
  h.Put(1, 0, 30, 30, std::array<float, 8>{}, 3.0f, 0, 2, 0.5f);

  const auto lb = rp::ComputeLetterbox(1440, 1080);
  std::vector<rp::Candidate_t>       scratch;
  ne_vision::NeDetectorBackendRes_t  res;
  rp::Postprocess(h.view, lb, 1440, 1080, 0.65f, 0.45f, scratch, res);

  ASSERT_EQ(res.armors.size(), 1u);
  const auto& a = res.armors[0];
  EXPECT_EQ(a.armor_id, "1");
  EXPECT_EQ(a.armor_color, 'R');
  const double s = 1440.0 / 640.0;
  EXPECT_NEAR(a.LT.x(), 100 * s, 1e-3);
  EXPECT_NEAR(a.LT.y(), (200 - 80) * s, 1e-3);
  EXPECT_NEAR(a.LB.y(), (230 - 80) * s, 1e-3);
  EXPECT_NEAR(a.RB.x(), 160 * s, 1e-3);
  EXPECT_NEAR(a.RT.x(), 160 * s, 1e-3);
  EXPECT_NEAR(a.RT.y(), (200 - 80) * s, 1e-3);
  EXPECT_NEAR(a.center.x(), 130 * s, 1e-3);
  EXPECT_NEAR(a.center.y(), (215 - 80) * s, 1e-3);
}

TEST(RknnDecode, ClampToImage)
{
  rp::Candidate_t c{};
  c.pts = {-50, 10, -50, 700, 700, 700, 700, 10}; // 超出 640 和补边区域
  c.cls = 0;
  c.color = 0;
  ne_vision::NeDetectorBackendRes_t res;
  rp::ToArmors({c}, rp::ComputeLetterbox(1440, 1080), 1440, 1080, res);
  ASSERT_EQ(res.armors.size(), 1u);
  EXPECT_DOUBLE_EQ(res.armors[0].LT.x(), 0.0);
  EXPECT_DOUBLE_EQ(res.armors[0].LT.y(), 0.0);
  EXPECT_DOUBLE_EQ(res.armors[0].RB.x(), 1439.0);
  EXPECT_DOUBLE_EQ(res.armors[0].RB.y(), 1079.0);
  EXPECT_EQ(res.armors[0].armor_color, 'B');
}

// NCHW float -> RKNN 原生 NC1HWC2 fp16（C 补齐到 c2 的倍数，补的通道填 0）
struct PackedF16
{
  std::array<std::vector<cv::float16_t>, rp::kNumHeads> buf;
  std::array<rp::HeadTensor_t, rp::kNumHeads>          view;

  PackedF16(const Heads& src, int c2)
  {
    const int c1 = (rp::kHeadChannels + c2 - 1) / c2;
    for (int h = 0; h < rp::kNumHeads; ++h)
    {
      const auto& t = src.view[h];
      const int   hw = t.h * t.w;
      buf[h].assign(static_cast<size_t>(c1) * hw * c2, cv::float16_t(0.0f));
      for (int c = 0; c < rp::kHeadChannels; ++c)
        for (int off = 0; off < hw; ++off)
          buf[h][(static_cast<size_t>(c / c2) * hw + off) * c2 + c % c2] =
              cv::float16_t(src.buf[h][static_cast<size_t>(c) * hw + off]);
      view[h] = {buf[h].data(), t.h, t.w, rp::HeadLayout::kNc1hwc2F16, c2};
    }
  }
};

// 把 NCHW float 的值先过一遍 fp16，和 NC1HWC2 fp16 解码结果应完全一致
void RoundToF16(Heads& h)
{
  for (auto& b : h.buf)
    for (auto& v : b)
      v = static_cast<float>(cv::float16_t(v));
}

void ExpectSameCandidates(const std::vector<rp::Candidate_t>& a,
                          const std::vector<rp::Candidate_t>& b)
{
  ASSERT_EQ(a.size(), b.size());
  for (size_t i = 0; i < a.size(); ++i)
  {
    for (int k = 0; k < 8; ++k)
      EXPECT_FLOAT_EQ(a[i].pts[k], b[i].pts[k]);
    EXPECT_FLOAT_EQ(a[i].obj_logit, b[i].obj_logit);
    EXPECT_FLOAT_EQ(a[i].cls_logit, b[i].cls_logit);
    EXPECT_EQ(a[i].color, b[i].color);
    EXPECT_EQ(a[i].cls, b[i].cls);
  }
}

TEST(RknnDecode, LetterboxNonSquareInput)
{
  // 640x480 输入：1440x1080 正好铺满，没有补边
  const auto lb = rp::ComputeLetterbox(1440, 1080, 640, 480);
  EXPECT_NEAR(lb.scale, 640.0 / 1440.0, 1e-12);
  EXPECT_EQ(lb.resized_w, 640);
  EXPECT_EQ(lb.resized_h, 480);
  EXPECT_EQ(lb.pad_x, 0);
  EXPECT_EQ(lb.pad_y, 0);

  const auto lb2 = rp::ComputeLetterbox(1280, 720, 640, 480);
  EXPECT_EQ(lb2.resized_w, 640);
  EXPECT_EQ(lb2.resized_h, 360);
  EXPECT_EQ(lb2.pad_y, 60);

  // 比 4:3 更窄的图：上下铺满、左右补边
  const auto lb3 = rp::ComputeLetterbox(1080, 1080, 640, 480);
  EXPECT_EQ(lb3.resized_w, 480);
  EXPECT_EQ(lb3.resized_h, 480);
  EXPECT_EQ(lb3.pad_x, 80);
  EXPECT_EQ(lb3.pad_y, 0);
}

TEST(RknnDecode, Nc1hwc2F16MatchesNchw)
{
  for (int c2 : {8, 16})
  {
    Heads h;
    const std::array<float, 8> raw{0.1f, -0.2f, 0.3f, 0.4f, -0.5f, 0.6f, 0.7f, -0.8f};
    h.Put(0, 2, 79, 3, raw, 1.5f, 0, 4);
    h.Put(1, 1, 5, 7, raw, 1.0f, 1, 3);
    h.Put(2, 0, 19, 19, raw, 2.0f, 1, 8, 6.0f);
    h.Put(2, 2, 0, 0, raw, 2.0f, 3, 1); // 颜色 3：丢弃
    RoundToF16(h);

    std::vector<rp::Candidate_t> ref, got;
    rp::DecodeHeads(h.view, rp::ObjLogitThreshold(0.65f), ref);
    const PackedF16 packed(h, c2);
    rp::DecodeHeads(packed.view, rp::ObjLogitThreshold(0.65f), got);
    ASSERT_EQ(ref.size(), 3u);
    ExpectSameCandidates(ref, got);
  }
}

TEST(RknnDecode, NonSquareHeadsEndToEnd)
{
  // 640x480 输入，检测头 80x60 / 40x30 / 20x15
  Heads h(640, 480);
  EXPECT_EQ(h.view[0].w, 80);
  EXPECT_EQ(h.view[0].h, 60);
  EXPECT_EQ(h.view[2].h, 15);

  // 装甲板在 640x480 坐标系里 LT(100,120) LB(100,150) RB(160,150) RT(160,120)
  // head 0 (stride 8)，anchor 0 (10x13)，网格 (x=10, y=15) -> 偏移 (80,120)
  const float pts[8] = {100, 120, 100, 150, 160, 150, 160, 120};
  std::array<float, 8> raw;
  for (int i = 0; i < 8; i += 2)
  {
    raw[i] = (pts[i] - 80.0f) / 10.0f;
    raw[i + 1] = (pts[i + 1] - 120.0f) / 13.0f;
  }
  h.Put(0, 0, 15, 10, raw, 3.0f, 0, 2, 6.0f);
  RoundToF16(h);
  const PackedF16 packed(h, 8);

  const auto lb = rp::ComputeLetterbox(1440, 1080, 640, 480);
  using Views = std::array<rp::HeadTensor_t, rp::kNumHeads>;
  for (const Views* view : {static_cast<const Views*>(&h.view), &packed.view})
  {
    std::vector<rp::Candidate_t>      scratch;
    ne_vision::NeDetectorBackendRes_t res;
    rp::Postprocess(*view, lb, 1440, 1080, 0.65f, 0.45f, scratch, res);
    ASSERT_EQ(res.armors.size(), 1u);
    const auto& a = res.armors[0];
    EXPECT_EQ(a.armor_id, "2");
    EXPECT_EQ(a.armor_color, 'B');
    const double s = 1440.0 / 640.0; // 没有补边
    // raw 经过 fp16 舍入，角点允许 0.05 px（640 坐标系）误差
    EXPECT_NEAR(a.LT.x(), 100 * s, 0.05 * s);
    EXPECT_NEAR(a.LT.y(), 120 * s, 0.05 * s);
    EXPECT_NEAR(a.RB.x(), 160 * s, 0.05 * s);
    EXPECT_NEAR(a.RB.y(), 150 * s, 0.05 * s);
  }
}
