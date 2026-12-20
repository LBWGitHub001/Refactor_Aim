#ifndef MODULES_PARAMS_INITIAL_HPP
#define MODULES_PARAMS_INITIAL_HPP

#include <string>
#include <utility>

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include "modules/params/assemble.hpp"
#endif
#include "modules/params/param_table.hpp"
#include "modules/tact.hpp"
#include "tools/yaml.hpp"

namespace modules
{

enum class Pipeline
{
  Mpc,
  Buff,
  Sentry
};

/// 只在 init 里读一次 YAML，展平后 publish 整张 `ParamTable`。
///
/// 运行期不重载文件。改值只走 `ParamModule` 的 OmniScope 入口。
/// `source` 含换行时按 YAML 文本解析（测试内嵌配置）；否则当文件路径打开。
template <typename App, Pipeline Kind = Pipeline::Mpc>
struct ParamsInitial : tact::ParaServer<App>
{
  /// @param app 装配根，声明顺序必须在 ParamModule 和消费者之前
  /// @param source 配置文件路径，或带换行的 YAML 文本
  explicit ParamsInitial(App & app, std::string source)
  : tact::ParaServer<App>(app), source_(std::move(source))
  {
    (void)Kind;
  }

  void init() override
  {
    YAML::Node node;
    if (source_.find('\n') != std::string::npos) {
      node = YAML::Load(source_);
    } else {
      node = YAML::LoadFile(tools::project_path(source_));
    }
    const auto & table =
      this->template publish<ParamTable, ParamTableTopic>(ParamTable::from_yaml(node));
#if defined(AUTO_AIM_RUNTIME) && defined(AUTO_AIM_WITH_OMNISCOPE)
    omniscope::init(assemble_logger(table.value()));
#else
    (void)table;
#endif
  }

private:
  std::string source_;
};

}  // namespace modules

#endif  // MODULES_PARAMS_INITIAL_HPP
