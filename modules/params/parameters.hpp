#ifndef MODULES_PARAMS_PARAMETERS_HPP
#define MODULES_PARAMS_PARAMETERS_HPP

#include <string>
#include <utility>

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include "modules/params/assemble.hpp"
#endif
#include "modules/params/param_table.hpp"
#include "tact/trigger/timer.hpp"
#include "tact/component/parameter.hpp"
#include "tools/yaml.hpp"

namespace modules
{

/// 启动时读一次 YAML，展平后写入 `ParamTopic`。
///
/// 文件路径相对工程根解析。运行期不重载文件，改值走 TacT `Parameter` 的 OmniScope 入口。
template <typename App>
struct Parameters : tact::Parameter<App>
{
  /// @param app 装配根，声明顺序必须在消费者之前
  /// @param source 配置文件路径，或带换行的 YAML 文本
  explicit Parameters(App & app, std::string source)
  : tact::Parameter<App>(app, resolve(std::move(source)))
  {
  }

  void init() override
  {
    tact::Parameter<App>::init();
#if defined(AUTO_AIM_RUNTIME) && defined(AUTO_AIM_WITH_OMNISCOPE)
    omniscope::init(assemble_logger(this->table->value()));
#endif
  }

private:
  static std::string resolve(std::string source)
  {
    if (source.find('\n') != std::string::npos) {
      return source;
    }
    return tools::project_path(source);
  }
};

}  // namespace modules

#endif  // MODULES_PARAMS_PARAMETERS_HPP
