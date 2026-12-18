# 各入口共用设备、工具与算法库。ROS 2 依赖只向哨兵程序传播。
include("${PROJECT_SOURCE_DIR}/cmake/ros2.cmake")
ros2_init()
ros2_find_messages()
ros2_setup_interfaces()

function(add_shared_module name)
  add_subdirectory("${PROJECT_SOURCE_DIR}/modules/${name}" "${PROJECT_BINARY_DIR}/modules/${name}")
endfunction()

add_shared_module(hardware)
add_shared_module(auto_aim)
add_shared_module(auto_buff)
add_shared_module(omniperception)

add_library(vision_tools STATIC
  ../tools/extended_kalman_filter.cpp
  ../tools/ransac_sine_fitter.cpp
  ../tools/trajectory.cpp
  ../tools/pid.cpp
  ../tools/crc.cpp
)
target_link_libraries(vision_tools PUBLIC tools)

# 对象库显式传入，保证导出程序和运行入口链接相同实现。
add_library(frame_support INTERFACE)
target_link_libraries(frame_support INTERFACE
  tact::yaml auto_aim $<TARGET_OBJECTS:auto_aim> vision_tools board_io fmt::fmt)
target_compile_definitions(frame_support INTERFACE AUTO_AIM_WITH_INFER=1)

auto_aim_add_app(auto_aim_debug_mpc auto_aim_debug_mpc frame_support)
auto_aim_add_app(waggle waggle frame_support)
auto_aim_add_app(auto_buff_debug_mpc auto_buff_debug_mpc frame_support auto_buff $<TARGET_OBJECTS:auto_buff>)
auto_aim_add_app(sentry_multithread sentry_multithread frame_support omniperception $<TARGET_OBJECTS:omniperception>)
if(USE_ROS2)
  ros2_use(sentry_multithread)
endif()
auto_aim_add_app(mt_auto_aim_debug mt_auto_aim_debug frame_support)
ros2_finalize()
