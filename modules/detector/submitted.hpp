#pragma once

#include <memory>
#include <string>
#include <utility>

#include "methods/detector/mt_detector.hpp"
#include "modules/tact.hpp"
#include "modules/detector/frame.hpp"


namespace modules::async_aim
{
using Detector = auto_aim::multithread::MultiThreadDetector;
struct Submitted
{
};
}  // namespace modules::async_aim
