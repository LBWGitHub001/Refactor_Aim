#ifndef MODULES_TACT_HPP
#define MODULES_TACT_HPP

/// 本线用到的 TacT 头。不带 Server / DataFanout / DataSelector。
#include "tact/component/config_path.hpp"
#include "tact/component/device.hpp"
#include "tact/component/initial.hpp"
#include "tact/component/module.hpp"
#include "tact/component/para_server.hpp"
#include "tact/component/param_table.hpp"
#include "tact/component/param_table_module.hpp"
#include "tact/component/param_table_server.hpp"
#include "tact/component/parameter.hpp"
#include "tact/component/process.hpp"
#include "tact/core/check/check_application.hpp"
#include "tact/core/data/timestamp.hpp"
#include "tact/memory/memory.hpp"
#include "tact/port/ports.hpp"
#include "tact/trigger/impl/task_loop.hpp"
#include "tact/trigger/input_trigger.hpp"
#include "tact/trigger/timer.hpp"

#endif  // MODULES_TACT_HPP
