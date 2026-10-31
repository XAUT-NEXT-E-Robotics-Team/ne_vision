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
// 全深度学习方案，四点模型，trt后端
// BY: NJQ

#pragma once

#include "ne_vision/backends/ne_detector_backend.hpp"

#include <memory>

#include "ne_cu_infer.h"

namespace ne_vision
{
namespace backend
{

class NeDetectorAdlTrt final : public NeDetectorBackend
{
public:
  NeDetectorAdlTrt();
  ~NeDetectorAdlTrt() override = default;

  bool Detect(const cv::Mat&          img,
              char                    our_color,
              NeDetectorBackendRes_t& res) override;

  std::string GetName() const override { return "ADL TRT Detector"; }

private:
  std::unique_ptr<NeCudaInfer> infer_uptr_;
  std::array<std::string, 9>   labels_to_str_;
};

} // namespace backend
} // namespace ne_vision
