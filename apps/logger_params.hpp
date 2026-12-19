#pragma once

#include <omniscope/omniscope.hpp>
#include <yaml-cpp/yaml.h>

namespace modules
{
struct LoggerParamsTopic
{
};
}  // namespace modules

namespace YAML
{
/// 复用 SDK 的字段默认值，由 TacT 解析同一份配置，避免日志系统再次打开 YAML。
template <>
struct convert<omniscope::RemoteLogger::Config>
{
  static bool decode(const Node & node, omniscope::RemoteLogger::Config & cfg)
  {
    cfg.control_port = node["control_port"].as<decltype(cfg.control_port)>(cfg.control_port);
    cfg.enable_remote = node["enable_remote"].as<decltype(cfg.enable_remote)>(cfg.enable_remote);
    cfg.enable_local = node["enable_local"].as<decltype(cfg.enable_local)>(cfg.enable_local);
    cfg.log_dir = node["log_dir"].as<decltype(cfg.log_dir)>(cfg.log_dir);
    cfg.var_buffer_size =
      node["var_buffer_size"].as<decltype(cfg.var_buffer_size)>(cfg.var_buffer_size);
    cfg.img_buffer_size =
      node["img_buffer_size"].as<decltype(cfg.img_buffer_size)>(cfg.img_buffer_size);
    cfg.img_width = node["img_width"].as<decltype(cfg.img_width)>(cfg.img_width);
    cfg.img_quality = node["img_quality"].as<decltype(cfg.img_quality)>(cfg.img_quality);
    cfg.heartbeat_interval_ms =
      node["heartbeat_interval_ms"].as<decltype(cfg.heartbeat_interval_ms)>(
        cfg.heartbeat_interval_ms);
    cfg.sender_name = node["sender_name"].as<decltype(cfg.sender_name)>(cfg.sender_name);
    cfg.app = node["app"].as<decltype(cfg.app)>(cfg.app);
    cfg.beacon_interval_ms =
      node["beacon_interval_ms"].as<decltype(cfg.beacon_interval_ms)>(cfg.beacon_interval_ms);
    cfg.head_timeout_ms =
      node["head_timeout_ms"].as<decltype(cfg.head_timeout_ms)>(cfg.head_timeout_ms);
    cfg.beacon_port = node["beacon_port"].as<decltype(cfg.beacon_port)>(cfg.beacon_port);
    return true;
  }
};
}  // namespace YAML
