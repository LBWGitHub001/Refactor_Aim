cmake_minimum_required(VERSION 3.16)

if(NOT AUTO_AIM_WITH_IO)
  message(STATUS "io: skipped (AUTO_AIM_WITH_IO=OFF)")
  return()
endif()

find_package(yaml-cpp REQUIRED)

add_subdirectory(gimbal/serial)

add_library(io STATIC
  camera/camera.cpp
  camera/hikrobot/hikrobot.cpp
  gimbal/gimbal.cpp
)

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
target_link_options(io PUBLIC
  "LINKER:-rpath-link,${_hik_libdir}")

target_link_libraries(io PUBLIC auto_aim::types tools MvCameraControl usb-1.0 yaml-cpp serial)
if(TARGET OmniScope::Cpp)
  target_link_libraries(io PUBLIC OmniScope::Cpp)
endif()
if(OpenCV_FOUND)
  target_link_libraries(io PUBLIC ${OpenCV_LIBS})
endif()
