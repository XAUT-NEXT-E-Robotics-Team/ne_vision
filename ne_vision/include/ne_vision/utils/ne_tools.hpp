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
// 一些小工具
// 啥都有，很杂

#pragma once

#include <cmath>
#include <tuple>
#include <utility>
#include <filesystem>

// 多平台判断
#if defined(__linux__)
#include <unistd.h>
#elif defined(__APPLE__)
#include <mach-o/dyld.h>
#include <vector>
#else
#error "Unsupported platform"
#endif

namespace ne_vision
{

// 帮你获取当前调用时，可执行文件的绝对路径

inline std::filesystem::path GetExecutablePath()
{
#if defined(__linux__)
  return std::filesystem::canonical("/proc/self/exe");
#elif defined(__APPLE__)
  uint32_t size = 0;
  _NSGetExecutablePath(nullptr, &size);
  std::vector<char> buffer(size);
  if (_NSGetExecutablePath(buffer.data(), &size) == 0)
    return std::filesystem::canonical(buffer.data());
  else
    throw std::runtime_error("Failed to get executable path");
#else
#error "Unsupported platform"
#endif
}

// /ABAB/巅峰NJQ太强了/ABAB
inline std::string GetExecutableDirStr()
{
  return GetExecutablePath().parent_path().string();
}

// /ABAB/巅峰NJQ太强了/ABAB/NJQ
inline std::filesystem::path GetExecutablePathStr()
{
  return GetExecutablePath().string();
}

// 外部应用不要直接调用detail的东西
namespace detail
{

// 遍历tuple
// 传入Func应该是[](auto){};
template <typename Tuple, typename Func>
inline void NeTraverseTuple(Tuple&& tuple, Func&& f)
{
  std::apply(
      [&](auto&&... elems) { (f(std::forward<decltype(elems)>(elems)), ...); },
      std::forward<Tuple>(tuple));
}

} // namespace detail

// 帮你从robot_id中判断类型
inline std::string GetArmorTypeFromId(std::string robot_id)
{
  if (robot_id == "outpost")
    return "outpost";
  else if (robot_id == "base" || robot_id == "1")
    return "large";
  else
    return "small";
}

// 帮你从robot_id中得到pitch角度
inline double GetPitchFromId(std::string robot_id)
{
  if (robot_id == "outpost")
    return -15 * M_PI / 180.0;
  else if (robot_id == "base" || robot_id == "1")
    return 15 * M_PI / 180.0;
  else
    return 15 * M_PI / 180.0; // 默认小装甲板也是15度
}

} // namespace ne_vision
