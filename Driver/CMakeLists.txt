if(NOT AUTO_AIM_WITH_IO)
  return()
endif()

add_subdirectory(serial_bus)

add_library(io STATIC
  hikCamera/camera.cpp
  hikCamera/hikrobot/hikrobot.cpp
)
add_library(auto_aim::io ALIAS io)

target_include_directories(io PUBLIC
  ${CMAKE_SOURCE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/hikCamera/hikrobot/include
)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64")
  set(_hik_libdir "${CMAKE_CURRENT_SOURCE_DIR}/hikCamera/hikrobot/lib/amd64")
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
  set(_hik_libdir "${CMAKE_CURRENT_SOURCE_DIR}/hikCamera/hikrobot/lib/arm64")
else()
  message(FATAL_ERROR "Unsupported architecture: ${CMAKE_HOST_SYSTEM_PROCESSOR}!")
endif()
target_link_directories(io PUBLIC ${_hik_libdir})
target_link_options(io PUBLIC "LINKER:-rpath-link,${_hik_libdir}")
target_link_libraries(io PUBLIC tools MvCameraControl usb-1.0 yaml-cpp serial_bus Eigen3::Eigen)
if(TARGET OmniScope::Cpp)
  target_link_libraries(io PUBLIC OmniScope::Cpp)
  target_compile_definitions(io PUBLIC AUTO_AIM_WITH_OMNISCOPE=1)
endif()
if(OpenCV_FOUND)
  target_link_libraries(io PUBLIC ${OpenCV_LIBS})
endif()

add_library(board_io STATIC usbcamera/usbcamera.cpp)
target_link_libraries(board_io PUBLIC io)
add_subdirectory(ros2)
