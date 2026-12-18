add_library(auto_aim OBJECT
  solver.cpp
  aimer.cpp
  tracker.cpp
  voter.cpp
  shooter.cpp
  multithread/commandgener.cpp
  multithread/mt_detector.cpp
  planner/planner.cpp
)
target_link_libraries(auto_aim PUBLIC tracking_core armor_selection board_io tinympcstatic vision_detector)
