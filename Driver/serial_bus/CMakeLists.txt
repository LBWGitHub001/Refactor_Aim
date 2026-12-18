# serialPro：header-only 协议栈 + serialib。按帧头 id 分发回调。
# 不 add_subdirectory(serialPro)：其根 CMake 会编 example，且 serialib 要求 CMake 3.22。
find_package(Threads REQUIRED)
add_library(serialib STATIC serialPro/thirdparty/serialib/serialib.cpp)
target_include_directories(serialib PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/serialPro/thirdparty/serialib)

add_library(serialPro INTERFACE)
target_include_directories(serialPro INTERFACE
  ${CMAKE_CURRENT_SOURCE_DIR}/serialPro/include
  ${CMAKE_CURRENT_SOURCE_DIR}/serialPro/msg_serializer)
target_link_libraries(serialPro INTERFACE serialib Threads::Threads)

# 总线负责帧协议和回调，公共头文件中的 UartPort 继承 serialPro。
add_library(serial_bus STATIC uart_port.cpp)
target_include_directories(serial_bus PUBLIC ${CMAKE_SOURCE_DIR})
target_link_libraries(serial_bus PUBLIC serialPro Eigen3::Eigen yaml-cpp)
if(TARGET OmniScope::Cpp)
  target_link_libraries(serial_bus PRIVATE OmniScope::Cpp)
  target_compile_definitions(serial_bus PRIVATE AUTO_AIM_WITH_OMNISCOPE=1)
endif()
