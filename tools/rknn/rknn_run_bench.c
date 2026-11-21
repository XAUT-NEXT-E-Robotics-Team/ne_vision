// RKNN 最小测速：只测 NPU 推理（rknn_run）和取输出（rknn_outputs_get），任意输入尺寸。
// 输入/输出的用法与 C++ 后端 ne_detector_adl_rknn 一致：
//   输入零拷贝（rknn_create_mem + rknn_set_io_mem，uint8 RGB NHWC，pass_through=0）；
//   输出 rknn_outputs_get(want_float=1)。
// 输入内容填 128/129（推理耗时与内容无关），每次迭代前由 CPU 重写一遍，和实际使用一样。
// 建议绑到大核运行（RK3576 的 CPU 4-7 是 A72），否则 outputs_get 会因为跑在 A53 上变慢：
//   taskset -c 4-7 ./rknn_run_bench model.rknn 0,0_1
//
// 板子上编译（只依赖 librknnrt）：
//   gcc -O2 -o rknn_run_bench tools/rknn/rknn_run_bench.c -lrknnrt
// 运行：
//   ./rknn_run_bench [-c 0,0_1] [-n 500] [-w 30] [-p] [-d] <model.rknn>
//   -c  core_mask，逗号分隔，取值 auto / 0 / 1 / 2 / 0_1 / 0_1_2 / all
//   -p  输入 pass_through=1：直接按模型原生格式（INT8 NHWC）写输入，运行时不再做 uint8->int8 转换。
//       mean 0 / std 255、zero_point -128 的模型里 int8 = uint8 - 128（即 uint8 ^ 0x80），CPU 上几乎零开销
//   -P  不跑第二遍（RKNN_FLAG_COLLECT_PERF_MASK 的 NPU 实际执行时间）
//   -d  打印第一个 core_mask 的逐层耗时（RKNN_QUERY_PERF_DETAIL）
//   -f  每次迭代记录 DDR（/sys/class/devfreq/dmc）和 NPU 频率，按 DDR 频率分组统计 rknn_run。
//       板子默认 dmc_ondemand 调频，DDR 会停在 1320/1968/2736 MHz 不同档位，rknn_run 差 50% 以上；
//       要稳定的数字请先锁频（需要 root）：
//         echo performance | sudo tee /sys/class/devfreq/dmc/governor /sys/class/devfreq/27700000.npu/governor
#define _GNU_SOURCE
#include <rknn_api.h>
#include <stdio.h>
#include <unistd.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static double now_ms(void)
{
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return ts.tv_sec * 1e3 + ts.tv_nsec / 1e6;
}

static int cmp_d(const void* a, const void* b)
{
  double x = *(const double*)a, y = *(const double*)b;
  return x < y ? -1 : x > y;
}

static void report(const char* name, double* v, int n)
{
  double s = 0;
  for (int i = 0; i < n; ++i) s += v[i];
  qsort(v, n, sizeof(double), cmp_d);
  printf("  %-12s mean %7.2f  p50 %7.2f  p95 %7.2f  max %7.2f ms\n", name, s / n,
         v[n / 2], v[(int)(n * 0.95)], v[n - 1]);
}

static long read_long(const char* path)
{
  FILE* f = fopen(path, "r");
  long v = -1;
  if (f) {
    if (fscanf(f, "%ld", &v) != 1) v = -1;
    fclose(f);
  }
  return v;
}

#define DMC_FREQ "/sys/class/devfreq/dmc/cur_freq"
#define NPU_FREQ "/sys/class/devfreq/27700000.npu/cur_freq"

// 按 DDR 频率分组报告（每组单独统计）
static void report_by_freq(double* v, long* ddr, long* npu, int n)
{
  long seen[16];
  int ns = 0;
  for (int i = 0; i < n; ++i) {
    int k = 0;
    while (k < ns && seen[k] != ddr[i]) ++k;
    if (k == ns && ns < 16) seen[ns++] = ddr[i];
  }
  double* tmp = malloc(sizeof(double) * n);
  for (int k = 0; k < ns; ++k) {
    int m = 0;
    long npu_min = -1, npu_max = -1;
    for (int i = 0; i < n; ++i)
      if (ddr[i] == seen[k]) {
        tmp[m++] = v[i];
        if (npu_min < 0 || npu[i] < npu_min) npu_min = npu[i];
        if (npu[i] > npu_max) npu_max = npu[i];
      }
    char name[64];
    snprintf(name, sizeof(name), "ddr %4ld MHz", seen[k] / 1000000);
    printf("  (%3d iters, npu %ld-%ld MHz)\n", m, npu_min / 1000000, npu_max / 1000000);
    report(name, tmp, m);
  }
  free(tmp);
}

static int parse_core(const char* s, rknn_core_mask* m)
{
  static const struct { const char* k; rknn_core_mask v; } t[] = {
      {"auto", RKNN_NPU_CORE_AUTO}, {"0", RKNN_NPU_CORE_0}, {"1", RKNN_NPU_CORE_1},
      {"2", RKNN_NPU_CORE_2},       {"0_1", RKNN_NPU_CORE_0_1},
      {"0_1_2", RKNN_NPU_CORE_0_1_2}, {"all", RKNN_NPU_CORE_ALL}};
  for (size_t i = 0; i < sizeof(t) / sizeof(t[0]); ++i)
    if (strcmp(s, t[i].k) == 0) { *m = t[i].v; return 0; }
  return -1;
}

static void* load_file(const char* path, size_t* size)
{
  FILE* f = fopen(path, "rb");
  if (!f) return NULL;
  fseek(f, 0, SEEK_END);
  *size = (size_t)ftell(f);
  fseek(f, 0, SEEK_SET);
  void* buf = malloc(*size);
  if (buf && fread(buf, 1, *size, f) != *size) { free(buf); buf = NULL; }
  fclose(f);
  return buf;
}

#define CHECK(call)                                                      \
  do {                                                                   \
    int r_ = (call);                                                     \
    if (r_ != RKNN_SUCC) { fprintf(stderr, "%s failed: %d\n", #call, r_); return 1; } \
  } while (0)

static int bench(void* model, size_t model_size, const char* core_s, int iters, int warmup,
                 uint32_t flags, int verbose, int pass_through, int detail, int freq)
{
  rknn_core_mask core;
  if (parse_core(core_s, &core)) { fprintf(stderr, "bad core mask %s\n", core_s); return 1; }
  rknn_context ctx = 0;
  CHECK(rknn_init(&ctx, model, (uint32_t)model_size, flags, NULL));
  if (core != RKNN_NPU_CORE_AUTO) CHECK(rknn_set_core_mask(ctx, core));

  rknn_input_output_num io;
  CHECK(rknn_query(ctx, RKNN_QUERY_IN_OUT_NUM, &io, sizeof(io)));
  rknn_tensor_attr in = {0};
  in.index = 0;
  CHECK(rknn_query(ctx, RKNN_QUERY_INPUT_ATTR, &in, sizeof(in)));
  if (verbose) {
    printf("input  %s [%u", in.name, in.dims[0]);
    for (uint32_t i = 1; i < in.n_dims; ++i) printf("x%u", in.dims[i]);
    printf("] fmt=%s type=%s\n", get_format_string(in.fmt), get_type_string(in.type));
    for (uint32_t k = 0; k < io.n_output; ++k) {
      rknn_tensor_attr a = {0};
      a.index = k;
      CHECK(rknn_query(ctx, RKNN_QUERY_OUTPUT_ATTR, &a, sizeof(a)));
      printf("output %s [%u", a.name, a.dims[0]);
      for (uint32_t i = 1; i < a.n_dims; ++i) printf("x%u", a.dims[i]);
      printf("] fmt=%s type=%s\n", get_format_string(a.fmt), get_type_string(a.type));
    }
  }
  // 输入 NHWC：dims = [1, H, W, 3]
  uint32_t h = in.fmt == RKNN_TENSOR_NHWC ? in.dims[1] : in.dims[2];
  uint32_t w = in.fmt == RKNN_TENSOR_NHWC ? in.dims[2] : in.dims[3];
  if (verbose)
    printf("input qnt zp=%d scale=%g\n", in.zp, in.scale);
  if (pass_through) {
    if (in.fmt != RKNN_TENSOR_NHWC || in.type != RKNN_TENSOR_INT8) {
      fprintf(stderr, "-p needs a native INT8 NHWC input\n");
      return 1;
    }
    in.pass_through = 1;  // 保持原生 type/fmt
  } else {
    in.type = RKNN_TENSOR_UINT8;
    in.fmt = RKNN_TENSOR_NHWC;
    in.pass_through = 0;
  }
  uint32_t w_stride = in.w_stride ? in.w_stride : w;
  size_t need = (size_t)w_stride * 3 * h;
  size_t alloc = need > in.size_with_stride ? need : in.size_with_stride;
  rknn_tensor_mem* mem = rknn_create_mem(ctx, (uint32_t)alloc);
  if (!mem) { fprintf(stderr, "rknn_create_mem failed\n"); return 1; }
  memset(mem->virt_addr, 128, alloc);
  CHECK(rknn_set_io_mem(ctx, mem, &in));

  rknn_output outs[8];
  double* t_run = malloc(sizeof(double) * iters);
  double* t_get = malloc(sizeof(double) * iters);
  double* t_hw = malloc(sizeof(double) * iters);
  long* f_ddr = malloc(sizeof(long) * iters);
  long* f_npu = malloc(sizeof(long) * iters);
  for (int it = -warmup; it < iters; ++it) {
    memset(outs, 0, sizeof(outs));
    for (uint32_t k = 0; k < io.n_output; ++k) outs[k].want_float = 1;
    // 和实际使用一样每帧由 CPU 重写输入（不计时），rknn_run 里包含运行时刷 cache 的开销
    memset(mem->virt_addr, 128 + (it & 1), need);
    double t0 = now_ms();
    CHECK(rknn_run(ctx, NULL));
    double t1 = now_ms();
    CHECK(rknn_outputs_get(ctx, io.n_output, outs, NULL));
    double t2 = now_ms();
    CHECK(rknn_outputs_release(ctx, io.n_output, outs));
    if (it < 0) continue;
    if (freq) {
      f_ddr[it] = read_long(DMC_FREQ);
      f_npu[it] = read_long(NPU_FREQ);
    }
    t_run[it] = t1 - t0;
    t_get[it] = t2 - t1;
    if (flags & RKNN_FLAG_COLLECT_PERF_MASK) {
      rknn_perf_run perf;
      CHECK(rknn_query(ctx, RKNN_QUERY_PERF_RUN, &perf, sizeof(perf)));
      t_hw[it] = perf.run_duration / 1000.0;
    }
  }
  if (detail) {
    rknn_perf_detail pd;
    CHECK(rknn_query(ctx, RKNN_QUERY_PERF_DETAIL, &pd, sizeof(pd)));
    printf("---- perf detail (core=%s) ----\n%s\n", core_s, pd.perf_data);
  }
  if (flags & RKNN_FLAG_COLLECT_PERF_MASK) {
    printf("[core=%-4s perf ] %d iters (RKNN_FLAG_COLLECT_PERF_MASK)\n", core_s, iters);
    report("npu_run", t_hw, iters);
  } else {
    printf("[core=%-4s] %d iters, input %ux%u%s\n", core_s, iters, w, h,
           pass_through ? ", pass_through" : "");
    if (freq) {
      double* copy = malloc(sizeof(double) * iters);
      memcpy(copy, t_run, sizeof(double) * iters);
      report_by_freq(copy, f_ddr, f_npu, iters);
      free(copy);
    }
    report("rknn_run", t_run, iters);
    report("outputs_get", t_get, iters);
  }
  free(t_run); free(t_get); free(t_hw); free(f_ddr); free(f_npu);
  rknn_destroy_mem(ctx, mem);
  rknn_destroy(ctx);
  return 0;
}

int main(int argc, char** argv)
{
  char cores[256] = "0,0_1";
  int iters = 500, warmup = 30, pass_through = 0, detail = 0, freq = 0, perf = 1, opt;
  while ((opt = getopt(argc, argv, "c:n:w:pdfP")) != -1) {
    switch (opt) {
      case 'c': snprintf(cores, sizeof(cores), "%s", optarg); break;
      case 'n': iters = atoi(optarg); break;
      case 'w': warmup = atoi(optarg); break;
      case 'p': pass_through = 1; break;
      case 'd': detail = 1; break;
      case 'f': freq = 1; break;
      case 'P': perf = 0; break;
      default: optind = argc + 1;
    }
  }
  if (optind != argc - 1 || iters < 2) {
    fprintf(stderr, "usage: %s [-c 0,0_1] [-n 500] [-w 30] [-p] [-d] [-f] [-P] <model.rknn>\n", argv[0]);
    return 2;
  }
  size_t size = 0;
  void* model = load_file(argv[optind], &size);
  if (!model) { fprintf(stderr, "cannot read %s\n", argv[optind]); return 1; }
  printf("model %s (%.1f MB)\n", argv[optind], size / 1e6);
  char list[256];
  snprintf(list, sizeof(list), "%s", cores);
  int first = 1;
  for (char* tok = strtok(list, ","); tok; tok = strtok(NULL, ",")) {
    if (bench(model, size, tok, iters, warmup, 0, first, pass_through, 0, freq)) return 1;
    first = 0;
  }
  // 第二遍：打开性能统计，读 NPU 实际执行时间（会拖慢 rknn_run，所以单独跑）
  if (!perf) {
    free(model);
    return 0;
  }
  snprintf(list, sizeof(list), "%s", cores);
  first = 1;
  for (char* tok = strtok(list, ","); tok; tok = strtok(NULL, ",")) {
    if (bench(model, size, tok, iters / 2, warmup, RKNN_FLAG_COLLECT_PERF_MASK, 0, pass_through,
              detail && first, 0))
      return 1;
    first = 0;
  }
  free(model);
  return 0;
}
