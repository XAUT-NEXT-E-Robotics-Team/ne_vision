#include "ne_preprocess.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include <cuda_runtime.h>
#include <cuda_fp16.h>
#include <opencv2/imgproc.hpp>

namespace ne_vision
{
namespace backend
{

template <typename T>
__global__ void prepare_data(uint8_t *src, int src_line_size, int src_width, int src_height,
                             T *dst, int dst_width, int dst_height, uint8_t const_value,
                             AffineMatrix d2s, int edge)
{
    //索引线程
    int thread_id = blockDim.x * blockIdx.x + threadIdx.x;
    if(thread_id >= edge)
    {
        return;
    }
    float m_x1 = d2s.value[0];
    float m_y1 = d2s.value[1];
    float m_z1 = d2s.value[2];
    float m_x2 = d2s.value[3];
    float m_y2 = d2s.value[4];
    float m_z2 = d2s.value[5];
    //将线程分配到像素
    int dx = thread_id % dst_width;
    int dy = thread_id / dst_width;
    float src_x = m_x1 * dx + m_y1 * dy + m_z1 + 0.5f;
    float src_y = m_x2 * dx + m_y2 * dy + m_z2 + 0.5f;
    float c0,c1,c2;
    if(src_x <= -1 || src_x >= src_width || src_y <= -1 || src_y >= src_height)
    {
        c0 = const_value;
        c1 = const_value;
        c2 = const_value;
    }
    else
    {
        int y_low = floorf(src_y);//下取整数
        int x_low = floorf(src_x);
        int y_high = y_low + 1;
        int x_high = x_low + 1;
        uint8_t const_value_ne[] = {const_value, const_value, const_value};
        float ly = src_y - y_low;
        float lx = src_x - x_low;
        float hy = 1 - ly;
        float hx = 1 - lx;
        float w1 = hy * hx, w2 = hy * lx, w3 = ly * hx, w4 = ly * lx;
        uint8_t *v1 = const_value_ne;
        uint8_t *v2 = const_value_ne;
        uint8_t *v3 = const_value_ne;
        uint8_t *v4 = const_value_ne;
        if (y_low >= 0)
        {
            if (x_low >= 0)
                v1 = src + y_low * src_line_size + x_low * 3;

            if (x_high < src_width)
                v2 = src + y_low * src_line_size + x_high * 3;
        }

        if (y_high < src_height)
        {
            if (x_low >= 0)
                v3 = src + y_high * src_line_size + x_low * 3;

            if (x_high < src_width)
                v4 = src + y_high * src_line_size + x_high * 3;
        }

        c0 = w1 * v1[0] + w2 * v2[0] + w3 * v3[0] + w4 * v4[0];
        c1 = w1 * v1[1] + w2 * v2[1] + w3 * v3[1] + w4 * v4[1];
        c2 = w1 * v1[2] + w2 * v2[2] + w3 * v3[2] + w4 * v4[2];
    }
    float t = c2;
    c2 = c0;
    c0 = t;
    c0 = c0 / 255.0f;
    c1 = c1 / 255.0f;
    c2 = c2 / 255.0f;
    int area = dst_width * dst_height;
    T *pdst_c0 = dst + dy * dst_width +dx;
    T *pdst_c1 = pdst_c0 + area;
    T *pdst_c2 = pdst_c1 + area;
    *pdst_c0 = c0;
    *pdst_c1 = c1;
    *pdst_c2 = c2;
    
}

void preprocess_kernel_img(uint8_t *src,int src_width,int src_height,void *dst,int dst_width,int dst_height,cudaStream_t stream,bool input_is_half)
{
    AffineMatrix s2d,d2s;
    float scale = std::min(dst_height / (float)src_height,dst_width/(float)src_width);
    s2d.value[0] = scale;
    s2d.value[1] = 0;
    s2d.value[2] = -scale * src_width * 0.5 + dst_width * 0.5;
    s2d.value[3] = 0;
    s2d.value[4] = scale;
    s2d.value[5] = -scale * src_height * 0.5 + dst_height * 0.5;
    cv::Mat m2x3_s2d(2, 3, CV_32F, s2d.value);
    cv::Mat m2x3_d2s(2, 3, CV_32F, d2s.value);
    cv::invertAffineTransform(m2x3_s2d, m2x3_d2s);
    memcpy(d2s.value, m2x3_d2s.ptr<float>(0), sizeof(d2s.value));

    int jobs = dst_height * dst_width;
    int threads = 256;//8个线程束
    int blocks = ceil(jobs / (float)threads);
    if (input_is_half)
    {
        prepare_data<__half><<<blocks,threads,0,stream>>>(
            src, src_width * 3, src_width, src_height,
            static_cast<__half*>(dst), dst_width, dst_height, 128, d2s, jobs);
    }
    else
    {
        prepare_data<float><<<blocks,threads,0,stream>>>(
            src, src_width * 3, src_width, src_height,
            static_cast<float*>(dst), dst_width, dst_height, 128, d2s, jobs);
    }
}

} // namespace backend
} // namespace ne_vision
