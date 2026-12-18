add_library(auto_aim OBJECT
  solver.cpp
  aimer.cpp
  target.cpp
  tracker.cpp
  voter.cpp
  shooter.cpp
  kalman_markers.cpp
  multithread/commandgener.cpp
  multithread/mt_detector.cpp
  planner/planner.cpp
)
target_link_libraries(auto_aim PUBLIC board_io tinympcstatic vision_detector)
