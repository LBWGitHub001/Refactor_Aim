add_library(omniperception OBJECT
    decider.cpp
    perceptron.cpp
)
target_link_libraries(omniperception board_io)
if(NOT NX)
  target_link_libraries(omniperception openvino::runtime)
endif()
