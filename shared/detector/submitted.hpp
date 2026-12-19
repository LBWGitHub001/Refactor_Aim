#pragma once

#include <memory>
#include <string>
#include <utility>

#include "shared/detector/mt_detector.hpp"
#include "shared/tact.hpp"
#include "shared/detector/frame.hpp"


namespace modules::async_aim
{
using Detector = auto_aim::multithread::MultiThreadDetector;
struct Submitted
{
};
}  // namespace modules::async_aim
