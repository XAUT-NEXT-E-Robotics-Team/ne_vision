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
// 全深度学习方案，四点模型，RKNN 后端（RK3576 NPU）。
// 预处理、后处理以 NX 上验证过的 TRT 后端为准：
//   letterbox 等比缩放居中，补边 128，BGR->RGB；/255 由模型里的 std=255 完成。
//   输入为 uint8 RGB NHWC，直接写进 rknn_create_mem 分配的 NPU 内存（零拷贝）。

#include "ne_detector_adl_rknn.hpp"

#include <cstring>
#include <fstream>
#include <stdexcept>
#include <string>

#include "ne_vision/utils/ne_log.hpp"
#include "ne_vision/utils/ne_param.hpp"

namespace ne_vision
{

std::unique_ptr<NeDetectorBackend> CreateDetectorBackend()
{
  return std::make_unique<backend::NeDetectorAdlRknn>();
}

namespace backend
{

namespace
{

using rknn_post::kHeadChannels;
using rknn_post::kInputSize;
using rknn_post::kNumHeads;
using rknn_post::kPadValue;

std::runtime_error RknnError(const std::string& what, int ret)
{
  return std::runtime_error("[RKNN] " + what + " failed, ret=" +
                            std::to_string(ret));
}

std::vector<uint8_t> ReadFile(const std::string& path)
{
  std::ifstream file(path, std::ios::binary | std::ios::ate);
  if (!file)
    throw std::runtime_error("[RKNN] model not found: " + path);
  const std::streamsize size = file.tellg();
  file.seekg(0, std::ios::beg);
  std::vector<uint8_t> data(static_cast<size_t>(size));
  if (size <= 0 || !file.read(reinterpret_cast<char*>(data.data()), size))
    throw std::runtime_error("[RKNN] failed to read model: " + path);
  return data;
}

rknn_core_mask ParseCoreMask(const std::string& s)
{
  if (s == "auto")
    return RKNN_NPU_CORE_AUTO;
  if (s == "0")
    return RKNN_NPU_CORE_0;
  if (s == "1")
    return RKNN_NPU_CORE_1;
  if (s == "0_1")
    return RKNN_NPU_CORE_0_1;
  if (s == "all")
    return RKNN_NPU_CORE_ALL;
  throw std::runtime_error("[RKNN] invalid rknn.core_mask '" + s +
                           "', expect auto / 0 / 1 / 0_1 / all");
}

// 4 维张量按 fmt 取出 N, C, H, W
bool GetNCHW(const rknn_tensor_attr& a, uint32_t (&nchw)[4])
{
  if (a.n_dims != 4)
    return false;
  if (a.fmt == RKNN_TENSOR_NCHW)
  {
    nchw[0] = a.dims[0], nchw[1] = a.dims[1], nchw[2] = a.dims[2],
    nchw[3] = a.dims[3];
    return true;
  }
  if (a.fmt == RKNN_TENSOR_NHWC)
  {
    nchw[0] = a.dims[0], nchw[1] = a.dims[3], nchw[2] = a.dims[1],
    nchw[3] = a.dims[2];
    return true;
  }
  return false;
}

std::string AttrToString(const rknn_tensor_attr& a)
{
  std::string dims;
  for (uint32_t i = 0; i < a.n_dims; ++i)
    dims += (i ? "x" : "") + std::to_string(a.dims[i]);
  return std::string(a.name) + " [" + dims + "] fmt=" +
         get_format_string(a.fmt) + " type=" + get_type_string(a.type) +
         " qnt=" + get_qnt_type_string(a.qnt_type) +
         " w_stride=" + std::to_string(a.w_stride) +
         " size_with_stride=" + std::to_string(a.size_with_stride);
}

} // namespace

NeDetectorAdlRknn::NeDetectorAdlRknn()
{
  try
  {
    Init();
  }
  catch (...)
  {
    Release();
    throw;
  }
}

NeDetectorAdlRknn::~NeDetectorAdlRknn() { Release(); }

void NeDetectorAdlRknn::Release()
{
  if (input_mem_ != nullptr)
  {
    rknn_destroy_mem(ctx_, input_mem_);
    input_mem_ = nullptr;
  }
  if (ctx_ != 0)
  {
    rknn_destroy(ctx_);
    ctx_ = 0;
  }
  input_view_.release();
  input_roi_.release();
}

void NeDetectorAdlRknn::Init()
{
  // NodeWrapper 存活期间持有参数锁，读完立即释放
  std::string model_path, core_mask_str;
  {
    auto adl = NV_PARAM["auto_aim"]["detector"]["adl"];
    model_path = adl["model_path"].as<std::string>("model/0526") + ".rknn";
    // 可选：NPU 核，auto / 0 / 1 / 0_1 / all
    core_mask_str = adl["rknn"]["core_mask"].as<std::string>("auto");
  }
  const rknn_core_mask core_mask = ParseCoreMask(core_mask_str);

  // rknn_init 会复制模型数据，之后可以释放
  {
    std::vector<uint8_t> model = ReadFile(model_path);
    int ret = rknn_init(&ctx_, model.data(),
                        static_cast<uint32_t>(model.size()), 0, nullptr);
    if (ret != RKNN_SUCC)
    {
      ctx_ = 0;
      throw RknnError("rknn_init(" + model_path + ")", ret);
    }
  }

  rknn_sdk_version ver{};
  if (rknn_query(ctx_, RKNN_QUERY_SDK_VERSION, &ver, sizeof(ver)) == RKNN_SUCC)
    NV_INFO("RKNN api {}, driver {}", ver.api_version, ver.drv_version);

  if (core_mask != RKNN_NPU_CORE_AUTO)
  {
    int ret = rknn_set_core_mask(ctx_, core_mask);
    if (ret != RKNN_SUCC)
      throw RknnError("rknn_set_core_mask(" + core_mask_str + ")", ret);
  }

  rknn_input_output_num io_num{};
  int ret = rknn_query(ctx_, RKNN_QUERY_IN_OUT_NUM, &io_num, sizeof(io_num));
  if (ret != RKNN_SUCC)
    throw RknnError("rknn_query(IN_OUT_NUM)", ret);
  if (io_num.n_input != 1 || io_num.n_output != kNumHeads)
    throw std::runtime_error(
        "[RKNN] expect 1 input and 3 outputs (model cut at detection heads), "
        "got " + std::to_string(io_num.n_input) + " / " +
        std::to_string(io_num.n_output) + ". Re-convert with tools/rknn/convert.py");

  // ---------------- 输入：1x640x640x3 ----------------
  input_attr_ = {};
  input_attr_.index = 0;
  ret = rknn_query(ctx_, RKNN_QUERY_INPUT_ATTR, &input_attr_, sizeof(input_attr_));
  if (ret != RKNN_SUCC)
    throw RknnError("rknn_query(INPUT_ATTR)", ret);
  NV_INFO("RKNN input: {}", AttrToString(input_attr_));
  uint32_t in[4];
  if (!GetNCHW(input_attr_, in) || in[0] != 1 || in[1] != 3 ||
      in[2] != kInputSize || in[3] != kInputSize)
    throw std::runtime_error("[RKNN] expect input 1x640x640x3, got " +
                             AttrToString(input_attr_));

  // 零拷贝输入：告诉运行时我们给的是 uint8 RGB NHWC，归一化 (mean 0, std 255)
  // 和类型转换由运行时/NPU 完成。
  input_attr_.type = RKNN_TENSOR_UINT8;
  input_attr_.fmt = RKNN_TENSOR_NHWC;
  input_attr_.pass_through = 0;
  const uint32_t w_stride =
      input_attr_.w_stride != 0 ? input_attr_.w_stride : kInputSize;
  if (w_stride < static_cast<uint32_t>(kInputSize))
    throw std::runtime_error("[RKNN] invalid input w_stride " +
                             std::to_string(w_stride));
  const size_t row_bytes = static_cast<size_t>(w_stride) * 3;
  const size_t need = row_bytes * kInputSize;
  const size_t alloc = std::max<size_t>(need, input_attr_.size_with_stride);

  input_mem_ = rknn_create_mem(ctx_, static_cast<uint32_t>(alloc));
  if (input_mem_ == nullptr || input_mem_->virt_addr == nullptr)
    throw std::runtime_error("[RKNN] rknn_create_mem failed");
  // 预填补边值；默认情况下 rknn_run 前运行时会刷 cache，CPU 写完不需要 rknn_mem_sync
  std::memset(input_mem_->virt_addr, kPadValue, alloc);
  ret = rknn_set_io_mem(ctx_, input_mem_, &input_attr_);
  if (ret != RKNN_SUCC)
    throw RknnError("rknn_set_io_mem(input)", ret);
  input_view_ = cv::Mat(kInputSize, kInputSize, CV_8UC3, input_mem_->virt_addr,
                        row_bytes);

  // ---------------- 输出：3 个 1x66xHxW 检测头 ----------------
  std::array<bool, kNumHeads> seen{};
  for (uint32_t i = 0; i < io_num.n_output; ++i)
  {
    rknn_tensor_attr a{};
    a.index = i;
    ret = rknn_query(ctx_, RKNN_QUERY_OUTPUT_ATTR, &a, sizeof(a));
    if (ret != RKNN_SUCC)
      throw RknnError("rknn_query(OUTPUT_ATTR)", ret);
    NV_INFO("RKNN output {}: {}", i, AttrToString(a));

    // rknn_outputs_get(want_float=1) 按 attr 的 fmt 输出，解码只支持 NCHW
    uint32_t d[4];
    if (a.fmt != RKNN_TENSOR_NCHW || !GetNCHW(a, d) || d[0] != 1 ||
        d[1] != static_cast<uint32_t>(kHeadChannels) || d[2] != d[3])
      throw std::runtime_error("[RKNN] expect NCHW output 1x66xHxW, got " +
                               AttrToString(a));
    int head = -1;
    for (int h = 0; h < kNumHeads; ++h)
      if (d[2] == static_cast<uint32_t>(kInputSize / rknn_post::kHeads[h].stride))
        head = h;
    if (head < 0 || seen[head])
      throw std::runtime_error("[RKNN] unexpected/duplicate output " +
                               AttrToString(a));
    seen[head] = true;
    output_head_[i] = head;
    head_bufs_[head].assign(static_cast<size_t>(d[1]) * d[2] * d[3], 0.0f);
    heads_[head] = {head_bufs_[head].data(), static_cast<int>(d[2]),
                    static_cast<int>(d[3])};
  }

  NV_INFO("Using RKNN backend for detector: {} (core_mask={})", model_path,
          core_mask_str);
}

void NeDetectorAdlRknn::PrepareInputLayout(int src_w, int src_h)
{
  lb_ = rknn_post::ComputeLetterbox(src_w, src_h);
  // 图像尺寸变了，补边区域也会变，整块重新填 128
  input_view_.setTo(cv::Scalar::all(kPadValue));
  input_roi_ = input_view_(
      cv::Rect(lb_.pad_x, lb_.pad_y, lb_.resized_w, lb_.resized_h));
  src_size_ = cv::Size(src_w, src_h);
}

bool NeDetectorAdlRknn::Detect(const cv::Mat&          img,
                               char                    /*our_color*/,
                               NeDetectorBackendRes_t& res)
{
  res.Clear();
  if (ctx_ == 0 || input_mem_ == nullptr)
  {
    NV_ERROR("RKNN backend is not initialized.");
    return false;
  }
  if (img.empty() || img.type() != CV_8UC3)
  {
    NV_ERROR("Input image is empty or not of type CV_8UC3.");
    return false;
  }

  if (img.size() != src_size_)
    PrepareInputLayout(img.cols, img.rows);

  // resize 到 640x480（1440x1080 时），BGR->RGB 直接写进 NPU 输入内存的中间区域
  cv::resize(img, resized_, cv::Size(lb_.resized_w, lb_.resized_h), 0, 0,
             cv::INTER_LINEAR);
  const uchar* roi_data = input_roi_.data;
  cv::cvtColor(resized_, input_roi_, cv::COLOR_BGR2RGB);
  if (input_roi_.data != roi_data) // 尺寸类型一致时 OpenCV 不会重新分配
  {
    NV_ERROR("RKNN input ROI was reallocated, input not written to NPU memory");
    src_size_ = {};
    return false;
  }

  int ret = rknn_run(ctx_, nullptr);
  if (ret != RKNN_SUCC)
  {
    NV_ERROR("rknn_run failed, ret={}", ret);
    return false;
  }

  rknn_output outs[kNumHeads];
  std::memset(outs, 0, sizeof(outs));
  for (int i = 0; i < kNumHeads; ++i)
  {
    auto& buf = head_bufs_[output_head_[i]];
    outs[i].index = static_cast<uint32_t>(i);
    outs[i].want_float = 1;
    outs[i].is_prealloc = 1;
    outs[i].buf = buf.data();
    outs[i].size = static_cast<uint32_t>(buf.size() * sizeof(float));
  }
  ret = rknn_outputs_get(ctx_, kNumHeads, outs, nullptr);
  if (ret != RKNN_SUCC)
  {
    NV_ERROR("rknn_outputs_get failed, ret={}", ret);
    return false;
  }

  rknn_post::Postprocess(heads_,
                         lb_,
                         img.cols,
                         img.rows,
                         conf_threshold_,
                         nms_threshold_,
                         scratch_,
                         res);
  rknn_outputs_release(ctx_, kNumHeads, outs);
  return true;
}

} // namespace backend
} // namespace ne_vision
