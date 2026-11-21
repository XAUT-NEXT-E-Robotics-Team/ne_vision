// RKNN 后端纯 CPU 后处理测试（不需要 NPU）。
// 构造检测头张量，检查解码公式、阈值、颜色/ignore 过滤、NMS 和 letterbox 还原。

#include <gtest/gtest.h>

#include <cmath>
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

  Heads()
  {
    for (int h = 0; h < rp::kNumHeads; ++h)
    {
      const int n = rp::kInputSize / rp::kHeads[h].stride;
      buf[h].assign(static_cast<size_t>(rp::kHeadChannels) * n * n, -10.0f);
      view[h] = {buf[h].data(), n, n};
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
