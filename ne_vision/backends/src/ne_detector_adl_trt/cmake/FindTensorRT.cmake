#[=======================================================================[.rst:
FindTensorRT
------------
查找 TensorRT C++ 推理运行库（nvinfer）。本模块位于 TRT 后端的 cmake/ 目录。

在 ne_detector_adl_trt/CMakeLists.txt 中使用::

  list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
  find_package(TensorRT MODULE REQUIRED)
  target_link_libraries(ne_vision PRIVATE TensorRT::nvinfer)

CMAKE_CURRENT_SOURCE_DIR 在上述调用位置指向 TRT 后端目录；这里追加的是
查找模块所在目录，TensorRT 的实际安装位置由下面的 find_path/find_library 查找。

默认搜索系统安装路径，支持多架构头文件和库目录。自定义安装位置可通过
TensorRT_ROOT 或 TENSORRT_ROOT 指定，也支持对应的环境变量。

提供 TensorRT::nvinfer 目标，以及 TensorRT_FOUND、TensorRT_VERSION、
TensorRT_INCLUDE_DIRS 和 TensorRT_LIBRARIES 变量。
CUDA 依赖需另外使用 find_package(CUDAToolkit) 查找。

本文由我们可爱的GPT大小姐生成

#]=======================================================================]

find_path(TensorRT_INCLUDE_DIR
    NAMES NvInfer.h
    HINTS
        "${TensorRT_ROOT}" "$ENV{TensorRT_ROOT}"
        "${TENSORRT_ROOT}" "$ENV{TENSORRT_ROOT}"
    PATH_SUFFIXES include "include/${CMAKE_LIBRARY_ARCHITECTURE}"
)

find_library(TensorRT_LIBRARY
    NAMES nvinfer
    HINTS
        "${TensorRT_ROOT}" "$ENV{TensorRT_ROOT}"
        "${TENSORRT_ROOT}" "$ENV{TENSORRT_ROOT}"
    PATH_SUFFIXES lib lib64 "lib/${CMAKE_LIBRARY_ARCHITECTURE}"
)

unset(TensorRT_VERSION)
if(EXISTS "${TensorRT_INCLUDE_DIR}/NvInferVersion.h")
    file(READ "${TensorRT_INCLUDE_DIR}/NvInferVersion.h" _TensorRT_version_header)

    # 兼容直接定义数字的旧版头文件，以及使用 TRT_*_ENTERPRISE 别名的新版头文件。
    foreach(_TensorRT_part MAJOR MINOR PATCH BUILD)
        string(REGEX MATCH
            "#define[ \t]+NV_TENSORRT_${_TensorRT_part}[ \t]+([0-9]+)"
            _TensorRT_match "${_TensorRT_version_header}")
        if(NOT _TensorRT_match)
            string(REGEX MATCH
                "#define[ \t]+TRT_${_TensorRT_part}_ENTERPRISE[ \t]+([0-9]+)"
                _TensorRT_match "${_TensorRT_version_header}")
        endif()
        set(_TensorRT_${_TensorRT_part} "${CMAKE_MATCH_1}")
    endforeach()

    if(NOT "${_TensorRT_MAJOR}" STREQUAL ""
       AND NOT "${_TensorRT_MINOR}" STREQUAL ""
       AND NOT "${_TensorRT_PATCH}" STREQUAL "")
        set(TensorRT_VERSION
            "${_TensorRT_MAJOR}.${_TensorRT_MINOR}.${_TensorRT_PATCH}")
        if(NOT "${_TensorRT_BUILD}" STREQUAL "")
            string(APPEND TensorRT_VERSION ".${_TensorRT_BUILD}")
        endif()
    endif()
endif()

include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(TensorRT
    REQUIRED_VARS TensorRT_INCLUDE_DIR TensorRT_LIBRARY
    VERSION_VAR TensorRT_VERSION
)

if(TensorRT_FOUND)
    set(TensorRT_INCLUDE_DIRS "${TensorRT_INCLUDE_DIR}")
    set(TensorRT_LIBRARIES "${TensorRT_LIBRARY}")

    if(NOT TARGET TensorRT::nvinfer)
        add_library(TensorRT::nvinfer UNKNOWN IMPORTED)
        set_target_properties(TensorRT::nvinfer PROPERTIES
            IMPORTED_LOCATION "${TensorRT_LIBRARY}"
            INTERFACE_INCLUDE_DIRECTORIES "${TensorRT_INCLUDE_DIR}"
        )
    endif()
endif()

mark_as_advanced(TensorRT_INCLUDE_DIR TensorRT_LIBRARY)

unset(_TensorRT_version_header)
unset(_TensorRT_match)
unset(_TensorRT_part)
unset(_TensorRT_MAJOR)
unset(_TensorRT_MINOR)
unset(_TensorRT_PATCH)
unset(_TensorRT_BUILD)
