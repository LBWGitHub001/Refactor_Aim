#ifndef MODULES_PARAMS_INITIAL_HPP
#define MODULES_PARAMS_INITIAL_HPP

#include <string>
#include <utility>

#include "modules/topics.hpp"
#include "modules/tact.hpp"

#include "modules/target/target_params.hpp"

namespace modules
{

/// 只在 init 里读 YAML 并 publish。模块之后用 ReadOnly::value()。
///
/// `source` 含换行时按 YAML 文本解析（测试内嵌配置）；否则当文件路径打开。
template <typename App>
struct ParamsInitial : tact::ParaServer<App>
{
  /// @param app 装配根，声明顺序必须在相机、UART 和三个算法模块之前
  /// @param source 配置文件路径，或带换行的 YAML 文本
  explicit ParamsInitial(App & app, std::string source)
  : tact::ParaServer<App>(app), source_(std::move(source))
  {
  }

  void init() override
  {
    if (source_.find('\n') != std::string::npos) {
      this->load_text(source_, "<params>");
    } else {
      this->load_file(source_);
    }
    this->template publish<io::CameraParams, modules::CameraParamsTopic>("");
    this->template publish<io::UartParams, modules::UartParamsTopic>("");
    this->template publish<auto_aim::DetectParams, modules::DetectParamsTopic>("");
    this->template publish<TargetParams, TargetParamsTopic>("");
    this->template publish<auto_aim::TrackParams, modules::TrackParamsTopic>("");
    this->template publish<auto_aim::PlannerParams, modules::PlannerParamsTopic>("");
  }

private:
  std::string source_;
};

}  // namespace modules

#endif  // MODULES_PARAMS_INITIAL_HPP
