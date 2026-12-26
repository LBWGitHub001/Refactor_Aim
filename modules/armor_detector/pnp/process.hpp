#pragma once

#include <cstdint>
#include <list>
#include <memory>

#include "methods/armor.hpp"
#include "methods/params/track_params.hpp"
#include "methods/tracker/solver/solver.hpp"
#include "modules/params/assemble.hpp"
#include "modules/tact.hpp"

namespace modules
{

struct ArmorDetector;

/// 仅使用静态内外参对检测到的装甲板做 IPPE PnP 与多解甄别，
/// 写入 `armor.pnp` 与云台系初值；不依赖实时 IMU 姿态，也不跑耗时的 BA。
struct ArmorPnpProcess : tact::Process<ArmorDetector>
{
  using Base = tact::Process<ArmorDetector>;

  tact::ParamReader params;
  auto_aim::Calibration calib;
  std::uint64_t generation = ~std::uint64_t{0};
  std::unique_ptr<auto_aim::Solver> solver;

  /// @param parent 父检测 Module
  explicit ArmorPnpProcess(ArmorDetector & parent) : Base(parent) {}

  void init() override
  {
    this->initParam(params);
    calib = assemble_calibration(params.value());
    generation = params.value().generation();
    solver = std::make_unique<auto_aim::Solver>(calib);
  }

  /// 对本帧检测到的所有装甲板执行轻量 IPPE PnP。
  std::list<auto_aim::Armor> apply(std::list<auto_aim::Armor> armors)
  {
    if (params.value().advanced(generation)) {
      calib = assemble_calibration(params.value());
      solver->apply_params(calib);
    }
    for (auto & armor : armors) {
      solver->solve_pnp(armor);
    }
    return armors;
  }
};

}  // namespace modules
