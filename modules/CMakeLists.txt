add_library(modules INTERFACE)
add_library(auto_aim::modules ALIAS modules)

target_include_directories(modules INTERFACE ${CMAKE_SOURCE_DIR})
target_link_libraries(modules INTERFACE tact::tact tact::yaml Eigen3::Eigen)
if(OpenCV_FOUND)
  target_link_libraries(modules INTERFACE ${OpenCV_LIBS})
  target_include_directories(modules INTERFACE ${OpenCV_INCLUDE_DIRS})
endif()
target_compile_features(modules INTERFACE cxx_std_17)

if(NX)
  add_subdirectory(detector/rt_infer)
endif()

if(AUTO_AIM_WITH_ALGO)
  add_subdirectory(planner/tinympc)
  if(TARGET Eigen3::Eigen)
    target_link_libraries(tinympcstatic PUBLIC Eigen3::Eigen)
  endif()

  add_library(auto_aim_algo STATIC
    armor.cpp
    target.cpp
    target/extended_kalman_filter.cpp
    tracker/solver/solver.cpp
    tracker/tracker.cpp
    planner/planner.cpp
    planner/trajectory.cpp
  )
  add_library(auto_aim::algo ALIAS auto_aim_algo)

  target_include_directories(auto_aim_algo PUBLIC ${CMAKE_SOURCE_DIR})
  target_link_libraries(auto_aim_algo PUBLIC Eigen3::Eigen tools tinympcstatic)
  if(TARGET OmniScope::Cpp)
    target_link_libraries(auto_aim_algo PUBLIC OmniScope::Cpp)
    target_sources(auto_aim_algo PRIVATE tracker/kalman_markers.cpp)
  endif()
  if(OpenCV_FOUND)
    target_link_libraries(auto_aim_algo PUBLIC ${OpenCV_LIBS})
  endif()
  if(TARGET fmt::fmt)
    target_link_libraries(auto_aim_algo PUBLIC fmt::fmt)
  endif()
  if(TARGET nlohmann_json::nlohmann_json)
    target_link_libraries(auto_aim_algo PUBLIC nlohmann_json::nlohmann_json)
  endif()

  if(AUTO_AIM_WITH_INFER)
    target_sources(auto_aim_algo PRIVATE
      detector/yolo.cpp
      detector/yolo/classifier.cpp
      detector/yolo/detector.cpp
      detector/yolo/yolov5.cpp
      detector/yolo/yolov8.cpp
      detector/yolo/yolo11.cpp
      detector/yolo/yolotup.cpp
    )
    if(NX)
      target_sources(auto_aim_algo PRIVATE detector/yolo/trt_engine.cpp)
      target_link_libraries(auto_aim_algo PUBLIC rt_infer)
    else()
      target_link_libraries(auto_aim_algo PUBLIC openvino::runtime)
    endif()
  endif()

  target_link_libraries(modules INTERFACE auto_aim_algo)
endif()

if(AUTO_AIM_WITH_IO)
  add_subdirectory(uart)

  add_library(io STATIC
    camera/camera.cpp
    camera/hikrobot/hikrobot.cpp
    uart/uart_port.cpp
  )
  add_library(auto_aim::io ALIAS io)

  target_include_directories(io PUBLIC
    ${CMAKE_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/camera/hikrobot/include
  )
  if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64")
    set(_hik_libdir "${CMAKE_CURRENT_SOURCE_DIR}/camera/hikrobot/lib/amd64")
  elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
    set(_hik_libdir "${CMAKE_CURRENT_SOURCE_DIR}/camera/hikrobot/lib/arm64")
  else()
    message(FATAL_ERROR "Unsupported architecture: ${CMAKE_HOST_SYSTEM_PROCESSOR}!")
  endif()
  target_link_directories(io PUBLIC ${_hik_libdir})
  target_link_options(io PUBLIC "LINKER:-rpath-link,${_hik_libdir}")
  target_link_libraries(io PUBLIC tools MvCameraControl usb-1.0 yaml-cpp serialPro Eigen3::Eigen)
  if(TARGET OmniScope::Cpp)
    target_link_libraries(io PUBLIC OmniScope::Cpp)
    target_compile_definitions(io PUBLIC AUTO_AIM_WITH_OMNISCOPE=1)
  endif()
  if(OpenCV_FOUND)
    target_link_libraries(io PUBLIC ${OpenCV_LIBS})
  endif()

  target_link_libraries(modules INTERFACE io)
endif()
if(TARGET OmniScope::Cpp)
  target_link_libraries(modules INTERFACE OmniScope::Cpp)
  target_compile_definitions(modules INTERFACE AUTO_AIM_WITH_OMNISCOPE=1)
endif()
if(TARGET nlohmann_json::nlohmann_json)
  target_link_libraries(modules INTERFACE nlohmann_json::nlohmann_json)
endif()
if(TARGET fmt::fmt)
  target_link_libraries(modules INTERFACE fmt::fmt)
endif()
if(AUTO_AIM_WITH_IO)
  target_compile_definitions(modules INTERFACE AUTO_AIM_WITH_IO=1)
endif()
if(AUTO_AIM_WITH_ALGO)
  target_compile_definitions(modules INTERFACE AUTO_AIM_WITH_ALGO=1)
endif()
if(AUTO_AIM_WITH_INFER)
  target_compile_definitions(modules INTERFACE AUTO_AIM_WITH_INFER=1)
endif()
