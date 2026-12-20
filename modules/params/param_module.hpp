#ifndef MODULES_PARAMS_PARAM_MODULE_HPP
#define MODULES_PARAMS_PARAM_MODULE_HPP

#include "tact/component/param_table_module.hpp"

namespace modules
{

template <typename App>
using ParamModule = tact::ParamTableModule<App>;

}  // namespace modules

#endif  // MODULES_PARAMS_PARAM_MODULE_HPP
