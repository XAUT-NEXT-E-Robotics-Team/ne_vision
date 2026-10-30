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

#include <memory>
#include <mutex>
#include <string_view>

#include "ne_hik_driver/ne_hik_driver.hpp"
#include "opencv2/opencv.hpp"

int main(int argc, char** argv)
{
  // 用 mutex 保护最新帧：std::atomic<std::shared_ptr<...>> 只有 libstdc++
  // 实现了该特化，Apple 的 libc++ 不支持，因此这里用 mutex 保证跨平台。
  std::mutex               frame_mtx;
  std::shared_ptr<cv::Mat> latest_frame;

  ne_vision::drivers::NeHikDriverParams_t params;
  params.pixel_format = ne_vision::drivers::NeHikPixelFormat_e::BGR8;
  if (argc > 1 && std::string_view(argv[1]) == "inverted")
  {
    params.image_orientation =
        ne_vision::drivers::NeHikImageOrientation_e::ROTATE_180;
  }

  ne_vision::drivers::NeHikDriver driver(
      "test_cam",
      [&latest_frame, &frame_mtx](cv::Mat&                       frame,
                                  std::chrono::steady_clock::time_point) {
        std::lock_guard<std::mutex> lock(frame_mtx);
        latest_frame = std::make_shared<cv::Mat>(frame.clone());
      },
      params);

  driver.Open();

  // imshow/waitKey 必须在主线程（X11/Qt GUI 线程）调用
  while (true)
  {
    std::shared_ptr<cv::Mat> frame;
    {
      std::lock_guard<std::mutex> lock(frame_mtx);
      frame = latest_frame;
    }
    if (frame && !frame->empty())
      cv::imshow("frame", *frame);
    if (cv::waitKey(1) == 27)
      break;
  }

  driver.Stop();
  return 0;
}
