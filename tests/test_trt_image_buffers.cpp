// Offline GPU smoke test; links ne_cu_infer.cpp.o and preprocess.cu.o.
// Pass the TensorRT engine path as argv[1]. No camera or serial port is opened.
#include "ne_cu_infer.h"

#include <iostream>
#include <stdexcept>

int main(int argc, char** argv)
{
  if (argc != 2)
    return 2;
  using ne_vision::backend::NeCudaInfer;
  {
    NeCudaInfer unused;
    unused.uninitmodel(); // Cleanup must also be safe before initialization.
  }
  NeCudaInfer infer;
  if (!infer.initModule(argv[1], 1, 22))
    return 1;

  const auto run = [&](const cv::Mat& image) {
    std::vector<cv::Mat> frames{image};
    if (infer.dointerfence(frames, 0.45f, 0.9f).size() != 1)
      throw std::runtime_error("Inference failed");
  };
  run(cv::Mat::zeros(480, 640, CV_8UC3));
  run(cv::Mat::zeros(1080, 1440, CV_8UC3)); // Grow to configured camera size.
  run(cv::Mat::zeros(1080, 1440, CV_8UC3)); // Reuse existing allocations.
  run(cv::Mat::zeros(240, 320, CV_8UC3));   // Smaller frames reuse capacity.
  cv::Mat padded = cv::Mat::zeros(1082, 1442, CV_8UC3);
  run(padded(cv::Rect(1, 1, 1440, 1080))); // Non-contiguous rows.

  std::vector<cv::Mat> invalid{cv::Mat::zeros(480, 640, CV_8UC1)};
  if (!infer.dointerfence(invalid, 0.45f, 0.9f).empty())
    return 1;
  infer.uninitmodel(); // Destructor will clean up again.
  std::cout << "PASS: resize, reuse, strided input, invalid input and cleanup\n";
}
