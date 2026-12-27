# 各入口共用设备、工具与算法库。
add_library(vision_tools STATIC
  ../tools/ransac_sine_fitter.cpp
)
target_link_libraries(vision_tools PUBLIC tools)

# 对象库显式传入，保证导出程序和运行入口链接相同实现。
add_library(frame_support INTERFACE)
target_link_libraries(frame_support INTERFACE
  auto_aim::modules tact::yaml armor_runtime $<TARGET_OBJECTS:armor_runtime> vision_tools board_io fmt::fmt)
target_compile_definitions(frame_support INTERFACE AUTO_AIM_WITH_INFER=1 AUTO_AIM_WITH_IO=1)

auto_aim_add_app(auto_aim auto_aim frame_support)
auto_aim_add_app(waggle waggle frame_support)
auto_aim_add_app(auto_buff auto_buff frame_support buff_runtime $<TARGET_OBJECTS:buff_runtime>)
auto_aim_add_app(infantry infantry frame_support buff_runtime $<TARGET_OBJECTS:buff_runtime>)
auto_aim_add_app(sentry sentry frame_support buff_runtime $<TARGET_OBJECTS:buff_runtime>)
auto_aim_add_app(auto_aim_pixel auto_aim_pixel frame_support auto_aim::pixel_modules)
auto_aim_add_app(offline_debug offline_debug frame_support)
