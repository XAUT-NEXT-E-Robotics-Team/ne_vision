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

#include "ne_detector_adl_ov.hpp"

#include <array>
#include <exception>
#include <filesystem>
#include <memory>

#include "ne_vision/utils/ne_log.hpp"
#include "ne_vision/utils/ne_param.hpp"

namespace ne_vision
{

// 获取本后端实例
std::unique_ptr<NeDetectorBackend> CreateDetectorBackend()
{
  return std::make_unique<backends::NeDetectorAdlOv>();
}

namespace backends
{

NeDetectorAdlOv::NeDetectorAdlOv()
{
  std::string model_path_str =
      NV_PARAM["auto_aim"]["detector"]["adl"]["model_path"].as<std::string>(
          "model/0526");

  std::string model_xml = model_path_str + ".xml";
  std::string model_bin = model_path_str + ".bin";
  if (!std::filesystem::exists(model_xml) ||
      !std::filesystem::exists(model_bin))
  {
    NV_ERROR("OpenVINO model not found: {}, {}", model_xml, model_bin);
    return;
  }
  infer_uptr_ = std::make_unique<OpenvinoInfer>(model_xml, model_bin, "AUTO");
  NV_INFO("Using OpenVINO backend for detector.");
}

bool NeDetectorAdlOv::Detect(const cv::Mat& img,
                             char /*our_color*/,
                             NeDetectorBackendRes_t& res)
{
  res.armors.clear();
  NV_ASSERT(!infer_uptr_ && "OpenVINO inference module is not initialized.");
  if (img.empty() || img.type() != CV_8UC3)
  {
    NV_ERROR("Input image is empty or not of type CV_8UC3.");
    return false;
  }

  // 当前模型将图像直接缩放到640x640，输出关键点需还原到原图坐标。
  constexpr double                        model_width = 640.0;
  constexpr double                        model_height = 640.0;
  const double                            scale_x = img.cols / model_width;
  const double                            scale_y = img.rows / model_height;
  static const std::array<std::string, 9> labels_to_str = {
      "7", "1", "2", "3", "4", "5", "outpost", "ignore", "base"};

  try
  {
    // 原有推理代码会修改输入Mat，使用副本保持调用方图像不变。
    std::vector<cv::Mat> batch = {img.clone()};
    const auto batch_results = infer_uptr_->dointerfence(batch, 0.45f, 0.65f);
    if (batch_results.size() != 1)
      return false;

    NeDetectorBackendRes_t result;
    for (const auto& obj : batch_results.front())
    {
      if (obj.label < 0 || obj.label >= static_cast<int>(labels_to_str.size()))
        continue;
      const auto& label = labels_to_str[obj.label];
      if (label == "ignore")
        continue;

      // 填颜色
      // TODO: 隐藏BUG，颜色字符
      NeDetectorBackendRes_t::Armor_t armor;
      armor.armor_id = label;
      switch (obj.color)
      {
      case 1: armor.armor_color = 'R'; break;
      case 0: armor.armor_color = 'B'; break;
      default: armor.armor_color = 'N'; break;
      }

      // 模型关键点顺序为LT、LB、RB、RT。
      armor.LT = {obj.landmarks[0] * scale_x, obj.landmarks[1] * scale_y};
      armor.LB = {obj.landmarks[2] * scale_x, obj.landmarks[3] * scale_y};
      armor.RT = {obj.landmarks[6] * scale_x, obj.landmarks[7] * scale_y};
      armor.RB = {obj.landmarks[4] * scale_x, obj.landmarks[5] * scale_y};
      armor.center = (armor.LT + armor.LB + armor.RT + armor.RB) / 4.0;
      result.armors.push_back(armor);
    }
    res.armors = std::move(result.armors);
    return true;
  }
  catch (const std::exception& e)
  {
    NV_ERROR("OpenVINO detection failed: {}", e.what());
    return false;
  }
}

} // namespace backends
} // namespace ne_vision
