#include "modules/params/param_table.hpp"

#include <cmath>
#include <cstdio>
#include <iostream>
#include <stdexcept>
#include <string>

namespace
{

int failures = 0;

void expect(bool cond, const char * msg)
{
  if (!cond) {
    std::cerr << "FAIL: " << msg << "\n";
    ++failures;
  }
}

}  // namespace

int main()
{
  const YAML::Node node = YAML::Load(R"(
roi:
  x: 420
  y: 50
ekf:
  m_ax: 12.5
  enable_ego_acc: true
  normal:
    p0: [1, 0.5]
fire_thresh: 0.03125
yaw_offset: 2
enemy_color: blue
classify_model: assets/tiny_resnet.onnx
Q_yaw: [9e6, 0]
)");
  auto table = modules::ParamTable::from_yaml(node);
  expect(table.get<int>("roi.x") == 420, "flatten roi.x");
  expect(table.get<double>("ekf.m_ax") == 12.5, "flatten nested double");
  expect(table.get<bool>("ekf.enable_ego_acc"), "flatten bool");
  expect(table.get<std::vector<double>>("ekf.normal.p0").size() == 2, "flatten sequence");
  expect(table.get<double>("fire_thresh") == 0.03125, "flatten fire_thresh");
  expect(table.get<std::string>("enemy_color") == "blue", "flatten string");
  expect(
    table.get<std::string>("classify_model") == "assets/tiny_resnet.onnx", "path stays string");
  expect(table.get<std::vector<double>>("Q_yaw")[0] == 9e6, "scientific sequence");
  expect(table.generation() == 0, "initial generation");

  table.set("fire_thresh", 0.01);
  expect(table.get<double>("fire_thresh") == 0.01, "set existing double");
  expect(table.generation() == 1, "generation after set");

  bool unknown_threw = false;
  try {
    table.set("missing_key", 1.0);
  } catch (const std::runtime_error &) {
    unknown_threw = true;
  }
  expect(unknown_threw, "set unknown key fails");
  expect(table.generation() == 1, "failed set does not bump generation");

  bool type_threw = false;
  try {
    table.set("fire_thresh", true);
  } catch (const std::runtime_error &) {
    type_threw = true;
  }
  expect(type_threw, "set type change fails");

  expect(std::abs(table.get<double>("yaw_offset") - 2.0) < 1e-12, "angle stored as degrees");

  if (failures == 0) {
    std::printf("param_table_test: ok\n");
    return 0;
  }
  std::fprintf(stderr, "param_table_test: %d failure(s)\n", failures);
  return 1;
}
