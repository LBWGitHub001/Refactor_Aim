add_library(modules STATIC
  uart/uart.cpp
  armor_detector/armor_detector.cpp
  armor_tracker/armor_tracker.cpp
  buff_detector/buff_detector.cpp
  buff_tracker/buff_tracker.cpp
  mode_router/mode_router.cpp
  command_arbiter/command_arbiter.cpp
  omni_nav/omni_nav.cpp
  planner/planner.cpp
  debug_viz/debug_viz.cpp
  sentry/sentry.cpp
)
add_library(auto_aim::modules ALIAS modules)

target_include_directories(modules PUBLIC ${CMAKE_SOURCE_DIR})
target_link_libraries(modules PUBLIC tact::tact tact::yaml Eigen3::Eigen)
if(OpenCV_FOUND)
  target_link_libraries(modules PUBLIC ${OpenCV_LIBS})
  target_include_directories(modules PUBLIC ${OpenCV_INCLUDE_DIRS})
endif()
target_compile_features(modules PUBLIC cxx_std_20)

if(NX)
  add_subdirectory(../third_party/rt_infer rt_infer)
endif()

if(AUTO_AIM_WITH_ALGO)
  add_subdirectory(../third_party/tinympc tinympc)
  if(TARGET Eigen3::Eigen)
    target_link_libraries(tinympcstatic PUBLIC Eigen3::Eigen)
  endif()

  # 图像检测和装甲板类型由所有入口共享，各跟踪实现单独链接。
  add_library(vision_detector STATIC
    ../methods/armor.cpp
    ../methods/detector/light_corner_corrector.cpp
    ../methods/detector/number_classifier.cpp
  )
  target_include_directories(vision_detector PUBLIC ${CMAKE_SOURCE_DIR})
  target_link_libraries(vision_detector PUBLIC tools Eigen3::Eigen)
  add_library(aim_math STATIC ../methods/math/extended_kalman_filter.cpp)
  target_include_directories(aim_math PUBLIC ${CMAKE_SOURCE_DIR})
  target_link_libraries(aim_math PUBLIC Eigen3::Eigen)
  add_library(armor_selection STATIC ../methods/target/target.cpp)
  target_link_libraries(armor_selection PUBLIC vision_detector tools)
  add_library(tracking_core STATIC ../methods/tracker/track_state.cpp)
  target_link_libraries(tracking_core PUBLIC aim_math vision_detector tools)
  add_library(auto_aim_algo STATIC
    ../methods/tracker/target_updater.cpp
    ../methods/tracker/solver/solver.cpp
    ../methods/planner/ballistics_poly.cpp
    ../methods/planner/planner.cpp
    ../methods/planner/trajectory.cpp
  )
  add_library(auto_aim::algo ALIAS auto_aim_algo)

  target_include_directories(auto_aim_algo PUBLIC ${CMAKE_SOURCE_DIR})
  target_link_libraries(auto_aim_algo PUBLIC tracking_core armor_selection Eigen3::Eigen tools tinympcstatic vision_detector)
  if(TARGET OmniScope::Cpp)
    target_link_libraries(auto_aim_algo PUBLIC OmniScope::Cpp)
    target_sources(tracking_core PRIVATE ../methods/tracker/kalman_markers.cpp)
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
      ../methods/detector/yolo.cpp
      ../methods/detector/yolo/classifier.cpp
      ../methods/detector/yolo/detector.cpp
      ../methods/detector/yolo/yolov5.cpp
      ../methods/detector/yolo/yolov8.cpp
      ../methods/detector/yolo/yolo11.cpp
      ../methods/detector/yolo/yolotup.cpp
    )
    if(NX)
      target_sources(vision_detector PRIVATE ../methods/detector/yolo/trt_engine.cpp)
      target_link_libraries(vision_detector PUBLIC rt_infer)
    else()
      target_link_libraries(vision_detector PUBLIC openvino::runtime)
    endif()
  endif()

  target_link_libraries(modules PUBLIC auto_aim_algo)

  add_library(pixel_auto_aim_algo STATIC
    ../methods/pixel_auto_aim/camera_model.cpp
    ../methods/pixel_auto_aim/frontend.cpp
    ../methods/pixel_auto_aim/robot_model.cpp
    ../methods/pixel_auto_aim/multi_tracker.cpp
  )
  target_include_directories(pixel_auto_aim_algo PUBLIC ${CMAKE_SOURCE_DIR})
  target_link_libraries(pixel_auto_aim_algo PUBLIC tracking_core vision_detector Eigen3::Eigen tools ${OpenCV_LIBS})
endif()

if(AUTO_AIM_WITH_IO)
  target_link_libraries(modules PUBLIC io)
endif()
if(TARGET OmniScope::Cpp)
  target_link_libraries(modules PUBLIC OmniScope::Cpp)
  target_compile_definitions(modules PUBLIC AUTO_AIM_WITH_OMNISCOPE=1)
endif()
if(TARGET nlohmann_json::nlohmann_json)
  target_link_libraries(modules PUBLIC nlohmann_json::nlohmann_json)
endif()
if(TARGET fmt::fmt)
  target_link_libraries(modules PUBLIC fmt::fmt)
endif()
if(AUTO_AIM_WITH_IO)
  target_compile_definitions(modules PUBLIC AUTO_AIM_WITH_IO=1)
endif()
if(AUTO_AIM_WITH_ALGO)
  target_compile_definitions(modules PUBLIC AUTO_AIM_WITH_ALGO=1)
endif()
if(AUTO_AIM_WITH_INFER)
  target_compile_definitions(modules PUBLIC AUTO_AIM_WITH_INFER=1)
endif()

if(AUTO_AIM_WITH_IO AND AUTO_AIM_WITH_INFER AND TARGET OmniScope::Cpp)
  find_package(Ceres REQUIRED)
  add_library(armor_runtime OBJECT
    ../methods/planner/aimer.cpp ../methods/target/voter.cpp
    ../methods/shooter/shooter.cpp ../methods/shooter/commandgener.cpp ../methods/detector/mt_detector.cpp)
  target_link_libraries(armor_runtime PUBLIC auto_aim_algo board_io)

  add_library(buff_runtime OBJECT
    ../methods/detector/buff/buff_type.cpp ../methods/detector/buff/buff_detector.cpp ../methods/detector/buff/yolo11_buff.cpp
    ../methods/tracker/buff/buff_solver.cpp ../methods/tracker/buff/buff_target.cpp ../methods/planner/buff/buff_aimer.cpp)
  target_compile_definitions(modules PUBLIC AUTO_AIM_WITH_BUFF_RUNTIME=1)
  target_link_libraries(buff_runtime PUBLIC modules auto_aim_algo board_io ${CERES_LIBRARIES} OmniScope::Cpp)
  if(NOT NX)
    target_link_libraries(buff_runtime PUBLIC openvino::runtime)
  endif()
endif()

add_library(pixel_auto_aim_modules STATIC
  pixel_detector/pixel_detector.cpp
  pixel_tracker/pixel_tracker.cpp
)
add_library(auto_aim::pixel_modules ALIAS pixel_auto_aim_modules)
target_include_directories(pixel_auto_aim_modules PUBLIC ${CMAKE_SOURCE_DIR})
target_link_libraries(pixel_auto_aim_modules PUBLIC auto_aim::modules)
if(AUTO_AIM_WITH_ALGO)
  target_link_libraries(pixel_auto_aim_modules PUBLIC pixel_auto_aim_algo)
endif()
