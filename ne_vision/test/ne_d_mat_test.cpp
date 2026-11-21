// NeDMat：进来时深拷贝一次，NeDMat 之间共享只读缓冲区，转成 cv::Mat 时返回独立副本。

#include <gtest/gtest.h>

#include "ne_vision/utils/ne_d_mat.hpp"

using ne_vision::NeDMat;

TEST(NeDMat, ConstructDeepCopiesSource)
{
  cv::Mat src(4, 4, CV_8UC3, cv::Scalar(1, 2, 3));
  NeDMat  d(src);
  src.setTo(cv::Scalar(9, 9, 9)); // 调用方复用自己的缓冲区
  EXPECT_NE(d.View().data, src.data);
  EXPECT_EQ(d.View().at<cv::Vec3b>(0, 0), cv::Vec3b(1, 2, 3));
}

TEST(NeDMat, CopiesShareBuffer)
{
  NeDMat a(cv::Mat(4, 4, CV_8UC1, cv::Scalar(7)));
  NeDMat b(a);
  NeDMat c;
  c = a;
  EXPECT_EQ(b.View().data, a.View().data);
  EXPECT_EQ(c.View().data, a.View().data);

  NeDMat moved(std::move(b));
  EXPECT_EQ(moved.View().data, a.View().data);
}

TEST(NeDMat, ConvertReturnsPrivateCopy)
{
  NeDMat  a(cv::Mat(4, 4, CV_8UC1, cv::Scalar(7)));
  cv::Mat m = a;
  m.setTo(cv::Scalar(0));
  EXPECT_NE(m.data, a.View().data);
  EXPECT_EQ(a.View().at<uchar>(0, 0), 7);
}

TEST(NeDMat, Empty)
{
  NeDMat e;
  EXPECT_TRUE(e.Empty());
  EXPECT_TRUE(static_cast<cv::Mat>(e).empty());
  NeDMat e2(cv::Mat{});
  EXPECT_TRUE(e2.Empty());
}
