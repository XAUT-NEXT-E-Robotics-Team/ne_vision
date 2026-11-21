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
// We have all known, that cv::Mat uses shallow copy. It is not good for
// multi-threading. If you try to copy a cv::Mat from a channel and you try to
// change it, it will change the original cv::Mat. It could be VERY DANGEROUS.
//
// So we wrap cv::Mat: NeDMat owns an immutable image.
//   - Constructing from a cv::Mat deep copies once, so the caller's buffer
//     (camera SDK buffer, reused VideoCapture frame...) may be reused freely.
//   - Copies of NeDMat share that immutable buffer (cv::Mat refcount is
//     atomic), so passing it through channels costs no image copy.
//     NeDMat never modifies its buffer, which is what makes sharing safe.
//   - Converting to cv::Mat returns a private deep copy that may be modified.
//   - View() gives read-only access without copying; do NOT write through it.
//
// 1440x1080 BGR: one deep copy is ~0.9 ms on RK3576. Before sharing, a frame
// was copied 6 times between UpdateFrame and the detector.

#pragma once

#include "opencv2/core/mat.hpp"

namespace ne_vision
{

class NeDMat final
{
public:
  NeDMat() = default;

  NeDMat(const cv::Mat& src)
  {
    if (!src.empty())
      mat_ = src.clone(); // the only deep copy on the way in
  }

  /* === Copy / Move: share the immutable buffer === */
  NeDMat(const NeDMat& other) = default;
  NeDMat& operator=(const NeDMat& other) = default;
  NeDMat(NeDMat&& other) noexcept = default;
  NeDMat& operator=(NeDMat&& other) noexcept = default;

  /* === Utility Functions === */
  // Private, modifiable deep copy.
  operator cv::Mat() const { return mat_.empty() ? cv::Mat() : mat_.clone(); }
  // Read-only view of the shared buffer, valid while this NeDMat is alive.
  const cv::Mat& View() const { return mat_; }
  bool           Empty() const { return mat_.empty(); }
  cv::Size       Size() const { return mat_.size(); }
  int            Type() const { return mat_.type(); }

private:
  cv::Mat mat_;
};

} // namespace ne_vision
