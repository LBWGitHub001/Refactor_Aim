#ifndef MODULES_PARAMS_INITIAL_HPP
#define MODULES_PARAMS_INITIAL_HPP

#include <string>
#include <utility>

#include "apps/driver_params_yaml.hpp"
#include "methods/params/model_params.hpp"
#include "modules/topics.hpp"
#include "modules/tact.hpp"

#include "methods/params/target_params.hpp"
#include "methods/params/aim_params.hpp"
#include "methods/params/buff_params.hpp"
#include "methods/params/sentry_params.hpp"
#ifdef AUTO_AIM_WITH_OMNISCOPE
#include "apps/logger_params.hpp"
#endif

namespace modules
{

enum class Pipeline
{
  Mpc,
  Async,
  Buff,
  Sentry
};

/// 只在 init 里读 YAML 并 publish。模块之后用 ReadOnly::value()。
///
/// `source` 含换行时按 YAML 文本解析（测试内嵌配置）；否则当文件路径打开。
template <typename App, Pipeline Kind = Pipeline::Mpc>
struct ParamsInitial : tact::ParaServer<App>
{
  /// @param app 装配根，声明顺序必须在相机、UART 和算法模块之前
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
      this->load_file(tools::project_path(source_));
    }
    this->template publish<io::CameraParams, modules::CameraParamsTopic>("");
    this->template publish<io::UartParams, modules::UartParamsTopic>("");
    if constexpr (Kind == Pipeline::Buff) {
      this->template publish<auto_aim::Calibration, CalibrationTopic>("");
      this->template publish<BuffParams, BuffParamsTopic>("");
      this->template publish<BuffModelParams, BuffModelTopic>("model");
    } else {
      this->template publish<auto_aim::DetectParams, DetectParamsTopic>("");
      this->template publish<auto_aim::TrackParams, TrackParamsTopic>("");
      if constexpr (Kind != Pipeline::Sentry)
        this->template publish<TargetParams, TargetParamsTopic>("");
      if constexpr (Kind == Pipeline::Mpc) {
        this->template publish<auto_aim::PlannerParams, PlannerParamsTopic>("");
      } else {
        this->template publish<AimParams, AimParamsTopic>("");
      }
      if constexpr (Kind == Pipeline::Sentry) {
#ifdef TACT_DUMP_NS
        // 通用结构图配置不含哨兵专属 USB 标定，导出时只登记总线。
        this->template publish<SentryParams, SentryParamsTopic>(SentryParams{});
#else
        this->template publish<SentryParams, SentryParamsTopic>("");
#endif
      }
    }
#if defined(AUTO_AIM_RUNTIME) && defined(AUTO_AIM_WITH_OMNISCOPE)
    const auto & logger =
      this->template publish<omniscope::RemoteLogger::Config, LoggerParamsTopic>("remote_logger");
    omniscope::init(logger.value());
#endif
  }

private:
  std::string source_;
};

}  // namespace modules

#endif  // MODULES_PARAMS_INITIAL_HPP
