# Jetson NX：-DNX=ON 时前端推理走 TensorRT，不再依赖 OpenVINO。
option(NX "Jetson NX TensorRT inference" OFF)

if(NX)
  message(STATUS "NX=ON: TensorRT inference, OpenVINO disabled")
  add_compile_definitions(SP_NX=1)

  if(NOT CUDA_ROOT)
    set(CUDA_ROOT "/usr/local/cuda" CACHE PATH "CUDA toolkit root")
  endif()
  if(NOT TENSORRT_ROOT)
    set(TENSORRT_ROOT "" CACHE PATH "TensorRT root (include/ and lib/)")
  endif()

  list(PREPEND CMAKE_PREFIX_PATH "${CUDA_ROOT}")
  find_package(CUDAToolkit REQUIRED)

  set(_trt_inc_hints
    ${TENSORRT_ROOT}/include
    /usr/include/aarch64-linux-gnu
    /usr/include/x86_64-linux-gnu
    /usr/include)
  set(_trt_lib_hints
    ${TENSORRT_ROOT}/lib
    ${TENSORRT_ROOT}/lib/aarch64-linux-gnu
    ${TENSORRT_ROOT}/lib/x86_64-linux-gnu
    /usr/lib/aarch64-linux-gnu
    /usr/lib/x86_64-linux-gnu
    /usr/lib)

  find_path(NVINFER_INCLUDE NvInfer.h HINTS ${_trt_inc_hints})
  find_library(NVINFER_LIB nvinfer HINTS ${_trt_lib_hints})
  find_library(NVONNXPARSER_LIB nvonnxparser HINTS ${_trt_lib_hints})
  if(NOT NVINFER_INCLUDE OR NOT NVINFER_LIB)
    message(FATAL_ERROR "TensorRT not found. Set -DTENSORRT_ROOT= to the Jetson TensorRT prefix.")
  endif()

  add_library(sp_tensorrt INTERFACE)
  target_include_directories(sp_tensorrt INTERFACE ${NVINFER_INCLUDE})
  target_link_libraries(sp_tensorrt INTERFACE ${NVINFER_LIB} CUDA::cudart)
  if(NVONNXPARSER_LIB)
    target_link_libraries(sp_tensorrt INTERFACE ${NVONNXPARSER_LIB})
    set(SP_HAS_ONNXPARSER TRUE CACHE INTERNAL "")
  endif()
else()
  message(STATUS "NX=OFF: OpenVINO inference")
  if(NOT OpenVINO_DIR)
    set(OpenVINO_DIR "/opt/intel/openvino_2024.6.0/runtime/cmake/" CACHE PATH "OpenVINO cmake dir")
  endif()
  find_package(OpenVINO QUIET)
  if(NOT OpenVINO_FOUND)
    message(STATUS "OpenVINO not found (OpenVINO_DIR=${OpenVINO_DIR})")
  endif()
endif()
