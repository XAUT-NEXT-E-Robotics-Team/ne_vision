#ifndef NE_PUBLIC_H
#define NE_PUBLIC_H
#include <cstdlib>
#include <iostream>
#define CHECK(status)                                          \
    do                                                         \
    {                                                          \
        auto ret = (status);                                   \
        if (ret != 0)                                          \
        {                                                      \
            std::cerr << "CUDA call failed: " << #status       \
                      << " at " << __FILE__ << ":" << __LINE__ \
                      << ", " << cudaGetErrorString(ret)       \
                      << " (" << ret << ")" << std::endl;      \
            abort();                                           \
        }                                                      \
    } while (0)

#define MAX_OUTPUT_BBOX_COUNT 1000

#endif
