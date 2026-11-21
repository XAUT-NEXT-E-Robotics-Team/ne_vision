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
// RKNN 后端性能测试（在 RK3576 板子上运行，不加入 ctest）。
//
// 用真实后端 NeDetectorAdlRknn（自瞄里实际调用的路径）逐帧调用 Detect()，
// 统计端到端耗时和后端内部的分段耗时（预处理 / rknn_run / 取输出 / 后处理），
// 扫描 NPU 核、预处理方式（rga / opencv）、输出方式（零拷贝 / rknn_outputs_get）。
// 最后对比 RGA 和 OpenCV 预处理的检测结果（原图坐标角点差）。
//
// 视频帧先解码进内存（不计入耗时），默认缩放到 1440x1080（实车相机分辨率）。
//
// 用法：
//   ne_rknn_bench --model ne_vision/model/0526.rknn --video ne_vision/test/video/test.mp4
//                 [--size 1440x1080|native] [--frames 200] [--warmup 30] [--iters 500]
//                 [--cores auto,0,1,0_1] [--pre rga,opencv] [--out zc,float] [--no-compare]

#include <sys/resource.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "opencv2/imgproc.hpp"
#include "opencv2/videoio.hpp"

#include "ne_detector_adl_rknn.hpp"
#include "ne_vision/utils/ne_param.hpp"

using ne_vision::backend::NeDetectorAdlRknn;
using Clock = std::chrono::steady_clock;

namespace
{

double MsSince(Clock::time_point t0)
{
  return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

double CpuSeconds()
{
  rusage ru{};
  getrusage(RUSAGE_SELF, &ru);
  return ru.ru_utime.tv_sec + ru.ru_utime.tv_usec * 1e-6 + ru.ru_stime.tv_sec +
         ru.ru_stime.tv_usec * 1e-6;
}

struct Stats_t
{
  double mean = 0, p50 = 0, p95 = 0, p99 = 0, max = 0;
};

Stats_t Summarize(std::vector<double> v)
{
  Stats_t s;
  if (v.empty())
    return s;
  std::sort(v.begin(), v.end());
  const auto pct = [&v](double p)
  { return v[std::min(v.size() - 1, static_cast<size_t>(p * (v.size() - 1) + 0.5))]; };
  s.mean = std::accumulate(v.begin(), v.end(), 0.0) / v.size();
  s.p50 = pct(0.50);
  s.p95 = pct(0.95);
  s.p99 = pct(0.99);
  s.max = v.back();
  return s;
}

void PrintRow(const std::string& name, const Stats_t& s)
{
  std::printf("  %-12s mean %6.2f  p50 %6.2f  p95 %6.2f  p99 %6.2f  max %6.2f ms\n",
              name.c_str(), s.mean, s.p50, s.p95, s.p99, s.max);
}

std::vector<std::string> SplitList(const std::string& s)
{
  std::vector<std::string> out;
  std::stringstream        ss(s);
  for (std::string item; std::getline(ss, item, ',');)
    out.push_back(item);
  return out;
}

struct Args_t
{
  std::string              model = "ne_vision/model/0526.rknn";
  std::string              video = "ne_vision/test/video/test.mp4";
  std::string              size = "1440x1080";
  int                      frames = 200;
  int                      warmup = 30;
  int                      iters = 500;
  std::vector<std::string> cores{"auto", "0", "1", "0_1"};
  std::vector<std::string> pres{"rga", "opencv"};
  std::vector<std::string> outs{"zc", "float"};
  bool                     compare = true;
};

Args_t ParseArgs(int argc, char** argv)
{
  Args_t a;
  for (int i = 1; i < argc; ++i)
  {
    const std::string k = argv[i];
    const auto next = [&]() -> std::string
    {
      if (i + 1 >= argc)
        throw std::runtime_error("missing value for " + k);
      return argv[++i];
    };
    if (k == "--model") a.model = next();
    else if (k == "--video") a.video = next();
    else if (k == "--size") a.size = next();
    else if (k == "--frames") a.frames = std::stoi(next());
    else if (k == "--warmup") a.warmup = std::stoi(next());
    else if (k == "--iters") a.iters = std::stoi(next());
    else if (k == "--cores") a.cores = SplitList(next());
    else if (k == "--pre") a.pres = SplitList(next());
    else if (k == "--out") a.outs = SplitList(next());
    else if (k == "--no-compare") a.compare = false;
    else
      throw std::runtime_error("unknown argument: " + k);
  }
  return a;
}

std::vector<cv::Mat> LoadFrames(const Args_t& a)
{
  cv::VideoCapture cap(a.video);
  if (!cap.isOpened())
    throw std::runtime_error("cannot open video " + a.video);
  cv::Size target;
  if (a.size != "native")
  {
    const auto x = a.size.find('x');
    target = {std::stoi(a.size.substr(0, x)), std::stoi(a.size.substr(x + 1))};
  }
  std::vector<cv::Mat> frames;
  cv::Mat              f;
  while (static_cast<int>(frames.size()) < a.frames && cap.read(f))
  {
    cv::Mat r;
    if (!target.empty() && f.size() != target)
      cv::resize(f, r, target, 0, 0, cv::INTER_LINEAR);
    else
      r = f.clone();
    frames.push_back(r);
  }
  if (frames.empty())
    throw std::runtime_error("no frames decoded from " + a.video);
  return frames;
}

// 后端从 NV_PARAM 读配置；每种组合写一份临时 yaml 再创建后端
std::unique_ptr<NeDetectorAdlRknn> MakeBackend(const Args_t&      a,
                                               const std::string& core,
                                               const std::string& pre,
                                               const std::string& out)
{
  std::string stem = a.model;
  if (stem.size() > 5 && stem.substr(stem.size() - 5) == ".rknn")
    stem.resize(stem.size() - 5);
  const auto cfg = std::filesystem::temp_directory_path() / "ne_rknn_bench.yaml";
  {
    std::ofstream f(cfg);
    f << "auto_aim:\n  detector:\n    adl:\n      model_path: \""
      << std::filesystem::absolute(stem).string() << "\"\n      rknn:\n"
      << "        core_mask: \"" << core << "\"\n"
      << "        preprocess: \"" << pre << "\"\n"
      << "        zero_copy_output: " << (out == "zc" ? "true" : "false") << "\n";
  }
  if (!ne_vision::NeParam::Instance().Load(cfg.string(), false))
    throw std::runtime_error("failed to load " + cfg.string());
  auto backend = std::make_unique<NeDetectorAdlRknn>();
  std::filesystem::remove(cfg);
  return backend;
}

struct Result_t
{
  std::string name;
  Stats_t     e2e, pre, run, outs, post;
  double      fps = 0, cpu = 0;
};

Result_t Bench(const Args_t& a, const std::vector<cv::Mat>& frames,
               const std::string& core, const std::string& pre, const std::string& out)
{
  auto backend = MakeBackend(a, core, pre, out);
  // 后端可能回退（无 RGA / 输出不是 fp16），按实际生效的方式标注
  const std::string eff_pre = backend->UsingRga() ? "rga" : "opencv";
  const std::string eff_out = backend->UsingZeroCopyOutput() ? "zc" : "float";
  Result_t r;
  r.name = "core=" + core + " pre=" + eff_pre + " out=" + eff_out;

  ne_vision::NeDetectorBackendRes_t res;
  for (int i = 0; i < a.warmup; ++i)
    backend->Detect(frames[i % frames.size()], 'B', res);

  std::vector<double> e2e, tp, tr, to, tq;
  size_t              dets = 0, fails = 0;
  const double        cpu0 = CpuSeconds();
  const auto          wall0 = Clock::now();
  for (int i = 0; i < a.iters; ++i)
  {
    const auto t0 = Clock::now();
    if (!backend->Detect(frames[i % frames.size()], 'B', res))
      ++fails;
    e2e.push_back(MsSince(t0));
    const auto& st = backend->LastStageTimes();
    tp.push_back(st.preprocess);
    tr.push_back(st.run);
    to.push_back(st.outputs);
    tq.push_back(st.postprocess);
    dets += res.armors.size();
  }
  const double wall = MsSince(wall0) / 1000.0;
  r.fps = a.iters / wall;
  r.cpu = 100.0 * (CpuSeconds() - cpu0) / wall;
  r.e2e = Summarize(e2e);
  r.pre = Summarize(tp);
  r.run = Summarize(tr);
  r.outs = Summarize(to);
  r.post = Summarize(tq);

  std::printf("\n[%s] input %dx%d, %d iters, %.1f FPS, CPU %.0f%% (of one core), "
              "dets/frame %.2f, fails %zu\n",
              r.name.c_str(), backend->InputSize().width, backend->InputSize().height,
              a.iters, r.fps, r.cpu, static_cast<double>(dets) / a.iters, fails);
  PrintRow("Detect()", r.e2e);
  PrintRow("preprocess", r.pre);
  PrintRow("rknn_run", r.run);
  PrintRow("outputs", r.outs);
  PrintRow("postprocess", r.post);
  return r;
}

double CornerDist(const ne_vision::NeDetectorBackendRes_t::Armor_t& a,
                  const ne_vision::NeDetectorBackendRes_t::Armor_t& b)
{
  return ((a.LT - b.LT).norm() + (a.LB - b.LB).norm() + (a.RB - b.RB).norm() +
          (a.RT - b.RT).norm()) / 4.0;
}

// 同一帧分别用 OpenCV 和 RGA 预处理，比较检测结果（原图像素）
void ComparePreprocess(const Args_t& a, const std::vector<cv::Mat>& frames)
{
  auto ref = MakeBackend(a, "auto", "opencv", "zc");
  auto rga = MakeBackend(a, "auto", "rga", "zc");
  if (!rga->UsingRga())
  {
    std::printf("\n[compare] RGA not available, skipped\n");
    return;
  }
  ne_vision::NeDetectorBackendRes_t r0, r1;
  std::vector<double>               dist;
  size_t                            missing = 0, extra = 0, label_diff = 0, n_ref = 0;
  for (const auto& f : frames)
  {
    ref->Detect(f, 'B', r0);
    rga->Detect(f, 'B', r1);
    n_ref += r0.armors.size();
    std::vector<bool> used(r1.armors.size(), false);
    for (const auto& x : r0.armors)
    {
      int    best = -1;
      double best_d = 20.0; // 超过 20 px 视为没匹配上
      for (size_t j = 0; j < r1.armors.size(); ++j)
      {
        const double d = used[j] ? 1e9 : CornerDist(x, r1.armors[j]);
        if (d < best_d)
          best_d = d, best = static_cast<int>(j);
      }
      if (best < 0)
      {
        ++missing;
        continue;
      }
      used[best] = true;
      dist.push_back(best_d);
      if (x.armor_id != r1.armors[best].armor_id ||
          x.armor_color != r1.armors[best].armor_color)
        ++label_diff;
    }
    extra += std::count(used.begin(), used.end(), false);
  }
  const auto s = Summarize(dist);
  std::printf("\n[compare] RGA vs OpenCV preprocessing, %zu frames, %zu reference armors: "
              "matched %zu, missing %zu, extra %zu, label diff %zu\n",
              frames.size(), n_ref, dist.size(), missing, extra, label_diff);
  std::printf("  corner diff (original px): mean %.3f  p50 %.3f  p95 %.3f  max %.3f\n",
              s.mean, s.p50, s.p95, s.max);
}

} // namespace

int main(int argc, char** argv)
{
  try
  {
    const Args_t a = ParseArgs(argc, argv);
    const auto   frames = LoadFrames(a);
    std::printf("model %s, video %s, %zu frames cached at %dx%d, warmup %d, iters %d\n",
                a.model.c_str(), a.video.c_str(), frames.size(), frames[0].cols,
                frames[0].rows, a.warmup, a.iters);

    std::vector<Result_t> results;
    for (const auto& core : a.cores)
      for (const auto& pre : a.pres)
        for (const auto& out : a.outs)
          results.push_back(Bench(a, frames, core, pre, out));

    std::printf("\n%-36s %9s %9s %9s %9s %9s %7s %6s\n", "summary (mean ms)", "Detect",
                "pre", "run", "outputs", "post", "FPS", "CPU%");
    for (const auto& r : results)
      std::printf("%-36s %9.2f %9.2f %9.2f %9.2f %9.2f %7.1f %6.0f\n", r.name.c_str(),
                  r.e2e.mean, r.pre.mean, r.run.mean, r.outs.mean, r.post.mean, r.fps,
                  r.cpu);

    if (a.compare)
      ComparePreprocess(a, frames);
    return 0;
  }
  catch (const std::exception& e)
  {
    std::fprintf(stderr, "ne_rknn_bench: %s\n", e.what());
    return 1;
  }
}
