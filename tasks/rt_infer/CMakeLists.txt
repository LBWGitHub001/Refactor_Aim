# TensorRT 推理子模块。配置时读取 NvInferVersion.h，按主版本选择编译哪套 API。
#   7 / 8 / 9  → binding（enqueueV2 / destroy）
#   10 / 11    → tensor（enqueueV3 / delete）
if(NOT NX)
  return()
endif()

if(NOT NVINFER_INCLUDE OR NOT NVINFER_LIB)
  message(FATAL_ERROR "rt_infer requires TensorRT (NVINFER_INCLUDE / NVINFER_LIB).")
endif()

set(_trt_version_header "${NVINFER_INCLUDE}/NvInferVersion.h")
if(NOT EXISTS "${_trt_version_header}")
  message(FATAL_ERROR "NvInferVersion.h not found under ${NVINFER_INCLUDE}")
endif()

file(STRINGS "${_trt_version_header}" _trt_major_line REGEX "^#define[ \t]+NV_TENSORRT_MAJOR[ \t]+[0-9]+")
file(STRINGS "${_trt_version_header}" _trt_minor_line REGEX "^#define[ \t]+NV_TENSORRT_MINOR[ \t]+[0-9]+")
file(STRINGS "${_trt_version_header}" _trt_patch_line REGEX "^#define[ \t]+NV_TENSORRT_PATCH[ \t]+[0-9]+")
string(REGEX REPLACE ".*NV_TENSORRT_MAJOR[ \t]+([0-9]+).*" "\\1" RT_INFER_TRT_MAJOR "${_trt_major_line}")
string(REGEX REPLACE ".*NV_TENSORRT_MINOR[ \t]+([0-9]+).*" "\\1" RT_INFER_TRT_MINOR "${_trt_minor_line}")
string(REGEX REPLACE ".*NV_TENSORRT_PATCH[ \t]+([0-9]+).*" "\\1" RT_INFER_TRT_PATCH "${_trt_patch_line}")

if(NOT RT_INFER_TRT_MAJOR MATCHES "^[0-9]+$")
  message(FATAL_ERROR "Failed to parse TensorRT version from ${_trt_version_header}")
endif()
if(RT_INFER_TRT_MAJOR LESS 7 OR RT_INFER_TRT_MAJOR GREATER 11)
  message(FATAL_ERROR
    "rt_infer supports TensorRT 7-11, found ${RT_INFER_TRT_MAJOR}.${RT_INFER_TRT_MINOR}.${RT_INFER_TRT_PATCH}")
endif()

if(RT_INFER_TRT_MAJOR LESS 10)
  set(_rt_api "bindings")
  set(_rt_src src/runtime_bindings.cpp)
else()
  set(_rt_api "tensors")
  set(_rt_src src/runtime_tensors.cpp)
endif()
message(STATUS
  "rt_infer: TensorRT ${RT_INFER_TRT_MAJOR}.${RT_INFER_TRT_MINOR}.${RT_INFER_TRT_PATCH}, compile API=${_rt_api}")

add_library(rt_infer STATIC
  src/engine.cpp
  ${_rt_src}
)
target_include_directories(rt_infer PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_definitions(rt_infer
  PUBLIC
    RT_INFER_TRT_MAJOR=${RT_INFER_TRT_MAJOR}
    RT_INFER_TRT_MINOR=${RT_INFER_TRT_MINOR}
    RT_INFER_TRT_PATCH=${RT_INFER_TRT_PATCH}
)
target_link_libraries(rt_infer PUBLIC sp_tensorrt ${OpenCV_LIBS})
target_compile_features(rt_infer PUBLIC cxx_std_17)
