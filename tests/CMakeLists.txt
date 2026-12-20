if(NOT AUTO_AIM_WITH_ALGO)
  message(STATUS "tests: skipped (AUTO_AIM_WITH_ALGO=OFF)")
  return()
endif()

add_executable(standard_pipeline_test pipeline/standard_pipeline_test.cpp)
target_link_libraries(standard_pipeline_test PRIVATE mpc_debug_app)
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

foreach(app IN ITEMS mpc_debug auto_aim_debug_mpc waggle
                     auto_buff_debug_mpc sentry_multithread)
  if(TARGET ${app}_dump_struct)
    add_test(NAME struct_view_${app}
      COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/pipeline/struct_view_test.py"
              "${CMAKE_BINARY_DIR}/struct/${app}.json")
  endif()
endforeach()

if(AUTO_AIM_WITH_IO AND CMAKE_SYSTEM_NAME STREQUAL "Linux")
  add_executable(uart_gsm_test pipeline/uart_gsm_test.cpp)
  target_link_libraries(uart_gsm_test PRIVATE mpc_debug_app)
  target_compile_definitions(uart_gsm_test PRIVATE AUTO_AIM_UART_TEST=1)
  add_test(NAME uart_gsm COMMAND uart_gsm_test)
  set_tests_properties(uart_gsm PROPERTIES TIMEOUT 15)
endif()

add_executable(target_tracker_test pipeline/target_tracker_test.cpp)
target_link_libraries(target_tracker_test PRIVATE armor_selection tracking_core)
add_test(NAME target_tracker COMMAND target_tracker_test)

add_executable(solver_ba_check pipeline/solver_ba_check.cpp)
target_link_libraries(solver_ba_check PRIVATE auto_aim_algo yaml-cpp)
target_compile_definitions(solver_ba_check PRIVATE AUTO_AIM_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
add_test(NAME solver_ba COMMAND solver_ba_check)

if(TARGET auto_buff_debug_mpc_app AND NOT NX)
  add_executable(detector_process_test pipeline/detector_process_test.cpp)
  target_link_libraries(detector_process_test PRIVATE auto_buff_debug_mpc_app)
  add_test(NAME detector_process COMMAND detector_process_test)
endif()

if(UNIX)
  add_executable(exiter_test pipeline/exiter_test.cpp)
  target_include_directories(exiter_test PRIVATE ${PROJECT_SOURCE_DIR})
  target_link_libraries(exiter_test PRIVATE tact::tact)
  target_compile_definitions(exiter_test PRIVATE AUTO_AIM_RUNTIME=1)
  add_test(NAME app_exiter COMMAND exiter_test)
  set_tests_properties(app_exiter PROPERTIES TIMEOUT 10)
endif()

add_test(NAME component_boundary
  COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/pipeline/component_boundary_test.py")
