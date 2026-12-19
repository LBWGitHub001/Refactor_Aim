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
  add_subdirectory(../third_party/rt_infer rt_infer)
endif()

if(AUTO_AIM_WITH_ALGO)
  add_subdirectory(../third_party/tinympc tinympc)
  if(TARGET Eigen3::Eigen)
    target_link_libraries(tinympcstatic PUBLIC Eigen3::Eigen)
  endif()

  # 图像检测和装甲板类型由所有入口共享，各跟踪实现单独链接。
  add_library(vision_detector STATIC ../shared/armor.cpp)
  target_include_directories(vision_detector PUBLIC ${CMAKE_SOURCE_DIR})
  target_link_libraries(vision_detector PUBLIC tools Eigen3::Eigen)
  add_library(aim_math STATIC ../shared/math/extended_kalman_filter.cpp)
  target_include_directories(aim_math PUBLIC ${CMAKE_SOURCE_DIR})
  target_link_libraries(aim_math PUBLIC Eigen3::Eigen)
  add_library(armor_selection STATIC ../shared/target/target.cpp)
  target_link_libraries(armor_selection PUBLIC vision_detector tools)
  add_library(tracking_core STATIC ../shared/tracker/track_state.cpp)
  target_link_libraries(tracking_core PUBLIC aim_math vision_detector tools)
  add_library(auto_aim_algo STATIC
    ../shared/tracker/solver/solver.cpp
    ../shared/planner/planner.cpp
    ../shared/planner/trajectory.cpp
  )
  add_library(auto_aim::algo ALIAS auto_aim_algo)

  target_include_directories(auto_aim_algo PUBLIC ${CMAKE_SOURCE_DIR})
  target_link_libraries(auto_aim_algo PUBLIC tracking_core armor_selection Eigen3::Eigen tools tinympcstatic vision_detector)
  if(TARGET OmniScope::Cpp)
    target_link_libraries(auto_aim_algo PUBLIC OmniScope::Cpp)
    target_sources(tracking_core PRIVATE ../shared/tracker/kalman_markers.cpp)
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
    target_sources(vision_detector PRIVATE
      ../shared/detector/yolo.cpp
      ../shared/detector/yolo/classifier.cpp
      ../shared/detector/yolo/detector.cpp
      ../shared/detector/yolo/yolov5.cpp
      ../shared/detector/yolo/yolov8.cpp
      ../shared/detector/yolo/yolo11.cpp
      ../shared/detector/yolo/yolotup.cpp
    )
    if(NX)
      target_sources(vision_detector PRIVATE ../shared/detector/yolo/trt_engine.cpp)
      target_link_libraries(vision_detector PUBLIC rt_infer)
    else()
      target_link_libraries(vision_detector PUBLIC openvino::runtime)
    endif()
  endif()

  target_link_libraries(modules INTERFACE auto_aim_algo)
endif()

if(AUTO_AIM_WITH_IO)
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

if(AUTO_AIM_WITH_IO AND AUTO_AIM_WITH_INFER AND TARGET OmniScope::Cpp)
  find_package(Ceres REQUIRED)
  add_library(armor_runtime OBJECT
    ../shared/planner/aimer.cpp ../shared/tracker/tracker.cpp ../shared/target/voter.cpp
    ../shared/shooter/shooter.cpp ../shared/shooter/commandgener.cpp ../shared/detector/mt_detector.cpp)
  target_link_libraries(armor_runtime PUBLIC auto_aim_algo board_io)

  add_library(buff_runtime OBJECT
    ../shared/detector/buff/buff_type.cpp ../shared/detector/buff/buff_detector.cpp ../shared/detector/buff/yolo11_buff.cpp
    ../shared/tracker/buff/buff_solver.cpp ../shared/tracker/buff/buff_target.cpp ../shared/planner/buff/buff_aimer.cpp)
  target_link_libraries(buff_runtime PUBLIC auto_aim_algo board_io ${CERES_LIBRARIES} OmniScope::Cpp)
  if(NOT NX)
    target_link_libraries(buff_runtime PUBLIC openvino::runtime)
  endif()
endif()
