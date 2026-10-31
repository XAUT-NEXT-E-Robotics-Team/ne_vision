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
// 识别器后端头文件
// 无论是什么平台或者什么不同类型的实现，使用统计接口+编译选项快速调整
//
// 此处仅提供接口，关于参与读取均由具体后端实现完成，后端实现读取自瞄全局参数NE_PARAMS。
// Detect通过res输出识别结果，返回是否成功；尚未实现或推理失败时返回false。
// 注意：并非所有后端都会使用颜色，甚至推荐设计无视颜色的高效识别器。
//      此处颜色外部需保证正确传递'R'或'B'，但不保证后端会使用颜色信息。
//      后端结果装甲板颜色应反应正确颜色，不需与our_color一致。
//      是否使用该颜色应由应用层处理而非后端

#pragma once

#include <memory>
#include <string>
#include <vector>

#include "Eigen/Dense"
#include "opencv2/opencv.hpp"

namespace ne_vision
{

struct NeDetectorBackendRes_t
{
  void Clear() { armors.clear(); }

  // 有没有识别到取决于armors是否为空
  struct Armor_t
  {
    Eigen::Vector2d center;
    Eigen::Vector2d LT;
    Eigen::Vector2d LB;
    Eigen::Vector2d RT;
    Eigen::Vector2d RB;

    std::string armor_id;
    char        armor_color;
  };
  std::vector<Armor_t> armors;
};

class NeDetectorBackend
{

public:
  NeDetectorBackend() = default;
  virtual ~NeDetectorBackend() = default;

  // 不过有没有装甲板，只要不是错误就返回true
  virtual bool
  Detect(const cv::Mat& img, char our_color, NeDetectorBackendRes_t& res) = 0;

  virtual std::string GetName() const = 0;

private:
};

// 公共：获取后端实例，该函数必须被后端实现
std::unique_ptr<NeDetectorBackend> CreateDetectorBackend();

} // namespace ne_vision
