#ifndef APPS_MPC_DEBUG_PARAMS_INITIAL_HPP
#define APPS_MPC_DEBUG_PARAMS_INITIAL_HPP

#include <string>
#include <utility>

#include "modules/topics.hpp"
#include "modules/tact.hpp"

namespace mpc_debug
{

/// 只在 init 里读 YAML 并 publish。模块之后用 ReadOnly::value()。
///
/// 默认从文件载入；`from_text=true` 时 `source` 是 YAML 文本，给测试用。
template <typename App>
struct ParamsInitial : tact::ParaServer<App>
{
  /// @param app 装配根，声明顺序必须在相机、云台和四个模块之前
  /// @param source 配置文件路径，或 YAML 文本
  /// @param from_text 为真时按文本解析，不再打开文件
  explicit ParamsInitial(App & app, std::string source, bool from_text = false)
  : tact::ParaServer<App>(app), source_(std::move(source)), from_text_(from_text)
  {}

  void init() override
  {
    if (from_text_) {
      this->load_text(source_, "<params>");
    } else {
      this->load_file(source_);
    }
    this->template publish<io::CameraParams, modules::CameraParamsTopic>("");
    this->template publish<io::GimbalParams, modules::GimbalParamsTopic>("");
    this->template publish<auto_aim::DetectParams, modules::DetectParamsTopic>("");
    this->template publish<auto_aim::TrackParams, modules::TrackParamsTopic>("");
    this->template publish<auto_aim::PlannerParams, modules::PlannerParamsTopic>("");
  }

 private:
  std::string source_;
  bool from_text_;
};

}  // namespace mpc_debug

#endif  // APPS_MPC_DEBUG_PARAMS_INITIAL_HPP
