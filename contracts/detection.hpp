#ifndef CONTRACTS_DETECTION_HPP
#define CONTRACTS_DETECTION_HPP

#include <vector>

#include "contracts/image.hpp"
#include "methods/armor.hpp"
#include "tact/core/data/topic.hpp"

namespace contracts
{

using ArmorObservations = tact::Topic<"ArmorObservations">;
using BuffObservations = tact::Topic<"BuffObservations">;

/// 装甲板检测输出契约。
struct ArmorDetections
{
  ImageFrame image;
  std::vector<auto_aim::Armor> armors;
};

}  // namespace contracts

#endif  // CONTRACTS_DETECTION_HPP
