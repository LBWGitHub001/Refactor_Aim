#ifndef MODULES_PARAMS_INITIAL_HPP
#define MODULES_PARAMS_INITIAL_HPP

#include <string>
#include <utility>

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include "modules/params/assemble.hpp"
#endif
#include "modules/params/param_table.hpp"
#include "tact/component/param_table_server.hpp"
#include "tools/yaml.hpp"

namespace modules
{

/// 启动时读一次 YAML，展平后 publish 整张 `ParamTable`。
///
/// 文件路径相对工程根解析。运行期不重载文件。改值只走 `ParamTableModule`。
template <typename App>
struct ParamsInitial : tact::ParamTableServer<App>
{
  /// @param app 装配根，声明顺序必须在 ParamTableModule 和消费者之前
  /// @param source 配置文件路径，或带换行的 YAML 文本
  explicit ParamsInitial(App & app, std::string source)
  : tact::ParamTableServer<App>(app, resolve(std::move(source)))
  {
  }

  void init() override
  {
    tact::ParamTableServer<App>::init();
#if defined(AUTO_AIM_RUNTIME) && defined(AUTO_AIM_WITH_OMNISCOPE)
    omniscope::init(assemble_logger(this->table().value()));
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

#endif  // MODULES_PARAMS_INITIAL_HPP
