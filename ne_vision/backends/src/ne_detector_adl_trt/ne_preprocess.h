#ifndef PREPROCESS_H
#define PREPROCESS_H
#include <cstdint>

#include <cuda_runtime_api.h>

namespace ne_vision
{
namespace backend
{

struct AffineMatrix
{
    float value[6];
};
void preprocess_kernel_img(uint8_t *src,int src_width,int src_height,void *dst,int dst_width,int dst_height,cudaStream_t stream,bool input_is_half = false);

} // namespace backend
} // namespace ne_vision

#endif
