cmake_minimum_required(VERSION 3.16)
project(auto_aim VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(APPLE AND EXISTS /opt/homebrew)
  list(PREPEND CMAKE_PREFIX_PATH /opt/homebrew)
endif()
if(APPLE AND EXISTS /opt/homebrew/opt/opencv/lib/cmake/opencv5)
  set(OpenCV_DIR /opt/homebrew/opt/opencv/lib/cmake/opencv5 CACHE PATH "OpenCV CMake dir")
endif()

option(AUTO_AIM_BUILD_TESTS "Build pipeline tests" ON)
option(AUTO_AIM_VIEW_STRUCT "Write Application structure graphs into build/struct" ON)
option(AUTO_AIM_WITH_OMNISCOPE "Link OmniScope C++ SDK when OpenCV and fmt are available" ON)

if(APPLE)
  set(_default_io OFF)
else()
  set(_default_io ON)
endif()
option(AUTO_AIM_WITH_IO "Build hardware io (Camera/UART). Off on macOS." ${_default_io})

include("${CMAKE_SOURCE_DIR}/cmake/nx.cmake")

find_package(OpenCV QUIET)
find_package(fmt QUIET)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
if(NOT APPLE)
  find_package(nlohmann_json QUIET)
endif()

if(OpenCV_FOUND)
  message(STATUS "OpenCV ${OpenCV_VERSION} (${OpenCV_DIR})")
else()
  message(STATUS "OpenCV not found")
endif()

set(AUTO_AIM_WITH_ALGO ${OpenCV_FOUND} CACHE BOOL "Build auto_aim algorithm core" FORCE)

if(NX)
  set(_infer_default ON)
elseif(OpenVINO_FOUND AND NOT APPLE)
  set(_infer_default ON)
else()
  set(_infer_default OFF)
endif()
set(AUTO_AIM_WITH_INFER ${_infer_default} CACHE BOOL "Build YOLO / OpenVINO frontend" FORCE)

# TacT 作为子工程：关掉它自己的示例 / 测试。
set(TACT_BUILD_EXAMPLES OFF CACHE BOOL "Build TacT examples")
set(TACT_BUILD_TESTS OFF CACHE BOOL "Build TacT tests")
set(TACT_VIEW_STRUCT OFF CACHE BOOL "TacT example structure graphs")
set(TACT_WITH_YAML ON CACHE BOOL "Enable TacT ParaServer")
add_subdirectory(library/TacT)

if(AUTO_AIM_WITH_OMNISCOPE)
  if(OpenCV_FOUND AND (TARGET fmt::fmt OR fmt_FOUND) AND EXISTS "${CMAKE_SOURCE_DIR}/library/OmniScope/sdk/CMakeLists.txt")
    if(APPLE)
      set(CMAKE_DISABLE_FIND_PACKAGE_nlohmann_json TRUE)
    endif()
    add_subdirectory(library/OmniScope/sdk)
    if(APPLE)
      set(CMAKE_DISABLE_FIND_PACKAGE_nlohmann_json FALSE)
      find_package(nlohmann_json QUIET)
      if(TARGET omniscope_cpp)
        # macOS 没有 fdatasync，与 fsync 对齐。
        target_compile_definitions(omniscope_cpp PRIVATE fdatasync=fsync)
      endif()
    endif()
    message(STATUS "OmniScope C++ SDK: enabled")
  else()
    message(STATUS "OmniScope C++ SDK: skipped (need OpenCV and fmt)")
  endif()
endif()

include("${CMAKE_SOURCE_DIR}/cmake/DumpStructView.cmake")

add_subdirectory(tools)
add_subdirectory(modules)

function(auto_aim_add_app name ns)
  add_library(${name}_app INTERFACE)
  target_include_directories(${name}_app INTERFACE
    ${CMAKE_SOURCE_DIR}
    ${CMAKE_SOURCE_DIR}/apps/${name})
  target_link_libraries(${name}_app INTERFACE ${ARGN})
  target_compile_definitions(${name}_app INTERFACE AUTO_AIM_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
  if(NOT name STREQUAL "sentry_multithread" OR USE_ROS2)
    add_executable(${name} "${CMAKE_SOURCE_DIR}/apps/${name}/main.cpp")
    target_link_libraries(${name} PRIVATE ${name}_app)
  endif()
  auto_aim_add_struct_view(${name} ${name}_app ${ns})
endfunction()

auto_aim_add_app(mpc_debug mpc_debug auto_aim::modules)

if(AUTO_AIM_WITH_IO AND AUTO_AIM_WITH_INFER AND TARGET OmniScope::Cpp)
  add_subdirectory(apps)
endif()

if(AUTO_AIM_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()

message(STATUS "AUTO_AIM_WITH_IO=${AUTO_AIM_WITH_IO}")
message(STATUS "AUTO_AIM_WITH_ALGO=${AUTO_AIM_WITH_ALGO}")
message(STATUS "AUTO_AIM_WITH_INFER=${AUTO_AIM_WITH_INFER}")
message(STATUS "AUTO_AIM_WITH_OMNISCOPE=${AUTO_AIM_WITH_OMNISCOPE}")
