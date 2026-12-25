if(NOT AUTO_AIM_WITH_ALGO)
  message(STATUS "tests: skipped (AUTO_AIM_WITH_ALGO=OFF)")
  return()
endif()

add_executable(standard_pipeline_test pipeline/standard_pipeline_test.cpp)
target_link_libraries(standard_pipeline_test PRIVATE auto_aim_app)
target_compile_definitions(standard_pipeline_test PRIVATE AUTO_AIM_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
add_test(NAME standard_pipeline COMMAND standard_pipeline_test)

add_executable(param_table_test pipeline/param_table_test.cpp)
target_link_libraries(param_table_test PRIVATE auto_aim::modules)
add_test(NAME param_table COMMAND param_table_test)

if(TARGET frame_support)
  add_executable(frame_pipeline_test pipeline/frame_pipeline_test.cpp)
  target_link_libraries(frame_pipeline_test PRIVATE frame_support)
  target_compile_definitions(frame_pipeline_test PRIVATE AUTO_AIM_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
  add_test(NAME frame_pipeline COMMAND frame_pipeline_test)
endif()

foreach(app IN ITEMS auto_aim waggle auto_buff)
  if(TARGET ${app}_dump_struct)
    add_test(NAME struct_view_${app}
      COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/pipeline/struct_view_test.py"
              "${CMAKE_BINARY_DIR}/struct/${app}.json")
  endif()
endforeach()

if(AUTO_AIM_WITH_IO AND CMAKE_SYSTEM_NAME STREQUAL "Linux")
  add_executable(uart_gsm_test pipeline/uart_gsm_test.cpp)
  target_link_libraries(uart_gsm_test PRIVATE auto_aim_app)
  target_compile_definitions(uart_gsm_test PRIVATE AUTO_AIM_UART_TEST=1)
  add_test(NAME uart_gsm COMMAND uart_gsm_test)
  set_tests_properties(uart_gsm PROPERTIES TIMEOUT 15)
endif()

add_executable(target_tracker_test pipeline/target_tracker_test.cpp)
target_link_libraries(target_tracker_test PRIVATE armor_selection tracking_core)
add_test(NAME target_tracker COMMAND target_tracker_test)

add_executable(solver_ba_check pipeline/solver_ba_check.cpp)
target_link_libraries(solver_ba_check PRIVATE auto_aim::modules auto_aim_algo)
target_compile_definitions(solver_ba_check PRIVATE AUTO_AIM_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
add_test(NAME solver_ba COMMAND solver_ba_check)

if(TARGET auto_buff_app AND NOT NX)
  add_executable(detector_process_test pipeline/detector_process_test.cpp)
  target_link_libraries(detector_process_test PRIVATE auto_buff_app)
  add_test(NAME detector_process COMMAND detector_process_test)
endif()

add_test(NAME component_boundary
  COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/pipeline/component_boundary_test.py")

add_executable(e2e_benchmark_test pipeline/e2e_benchmark_test.cpp)
target_link_libraries(e2e_benchmark_test PRIVATE auto_aim_app)
target_compile_definitions(e2e_benchmark_test PRIVATE AUTO_AIM_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
add_test(NAME e2e_benchmark COMMAND e2e_benchmark_test)

add_executable(target_matching_test pipeline/target_matching_test.cpp)
target_link_libraries(target_matching_test PRIVATE auto_aim::modules auto_aim_algo)
target_compile_definitions(target_matching_test PRIVATE AUTO_AIM_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
add_test(NAME target_matching COMMAND target_matching_test)

add_executable(planner_kskip_test pipeline/planner_kskip_test.cpp)
target_link_libraries(planner_kskip_test PRIVATE auto_aim::modules auto_aim_algo)
target_compile_definitions(planner_kskip_test PRIVATE AUTO_AIM_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
add_test(NAME planner_kskip COMMAND planner_kskip_test)

add_executable(ballistics_poly_test pipeline/ballistics_poly_test.cpp)
target_link_libraries(ballistics_poly_test PRIVATE auto_aim::modules auto_aim_algo armor_runtime)
target_compile_definitions(ballistics_poly_test PRIVATE AUTO_AIM_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
add_test(NAME ballistics_poly COMMAND ballistics_poly_test)

add_executable(planner_rate_test pipeline/planner_rate_test.cpp)
target_link_libraries(planner_rate_test PRIVATE auto_aim::modules auto_aim_algo)
target_compile_definitions(planner_rate_test PRIVATE AUTO_AIM_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
add_test(NAME planner_rate COMMAND planner_rate_test)
