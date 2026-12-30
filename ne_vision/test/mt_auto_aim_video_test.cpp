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
//

#include <opencv2/highgui.hpp>
#include <filesystem>
#include <cstdlib>
#include <string>

#include "ne_vision/ne_auto_aim.hpp"
#include "ne_vision/utils/ne_log.hpp"
#include "ne_vision/utils/ne_param.hpp"

#include "opencv2/opencv.hpp"

using namespace ne_vision;

int main()
{

  const char* install_path_name = "NE_VISION_INSTALL_PATH";
  const char* install_path = std::getenv(install_path_name);
  if (!install_path)
  {
    NV_ERROR("Set NE_VISION_INSTALL_PATH to the install prefix");
    return 1;
  }

  std::string install_path_str = std::string(install_path);

  std::string video_path = install_path_str + "/share/test/video/test.mp4";
  std::string config_path = install_path_str + "/share/config/config.yaml";
  if (!std::filesystem::exists(config_path))
    config_path =
        install_path_str + "/share/ne_vision_reality/config/config.yaml";
  std::string out_path = install_path_str + "/share/test/video/out.mp4";

  NV_INFO("NE_VISION_INSTALL_PATH: {}", install_path);
  NV_INFO("Config Path: {}", config_path);
  NV_INFO("Video Path: {}", video_path);

  NeAutoAim  auto_aim;
  const auto config_node = NeParam::LoadYamlFile(
      config_path, install_path_str + "/share", GetExecutableDirStr());
  auto_aim.Start(config_node);
  if (!auto_aim.IsRunning())
    return 1;
  cv::VideoCapture cap(video_path);

  if (cap.isOpened())
  {
    cv::Mat frame;

    bool one_frame_mode = false;

    int             fourcc = cv::VideoWriter::fourcc('M', 'P', '4', 'V');
    cv::VideoWriter writer(out_path,
                           fourcc,
                           30,
                           cv::Size(cap.get(cv::CAP_PROP_FRAME_WIDTH),
                                    cap.get(cv::CAP_PROP_FRAME_HEIGHT)));

    while (1)
    {
      cap >> frame;
      if (frame.empty())
        break;
      auto_aim.UpdateRobotInfo('B', 20.0);
      auto_aim.UpdateTestImu();
      auto_aim.UpdateFrame(frame);

      // 核心异步处理，显示最近一次结果，不修改已交给检测器的图像。
      NeAutoAimResult_t result;
      auto_aim.GetResult(result);
      cv::Mat preview = frame.clone();
      cv::putText(preview,
                  cv::format("state=%d yaw=%.3f pitch=%.3f",
                             static_cast<int>(result.state),
                             result.control_ref.yaw,
                             result.control_ref.pitch),
                  {10, 30},
                  cv::FONT_HERSHEY_SIMPLEX,
                  0.65,
                  {0, 255, 0});
      writer.write(preview);
      cv::imshow("Auto-aim", preview);

      auto key = cv::waitKey(one_frame_mode ? 0 : 20);
      if (key == 27)
        break;
      if (key == 'p')
      {
        one_frame_mode = !one_frame_mode;
      }
    }
  }
  else
  {
    NV_ERROR("Failed to open video: {}", video_path);
    return 1;
  }

  auto_aim.Stop();
  return 0;
}
