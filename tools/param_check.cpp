#include <cstdio>
#include <fstream>
#include <iterator>
#include <string>
#include <utility>
#include <vector>

#include "modules/params/param_store.hpp"
#include "tools/yaml.hpp"

int main(int argc, char * argv[])
{
  std::string cmd = "check";
  std::string target = tools::default_robot_config_path();
  std::string templ = tools::default_template_path();
  std::string backup_dir = tools::default_robot_backup_dir();
  std::string restore_name;
  bool json_out = false;
  bool force = false;
  std::vector<std::pair<std::string, std::string>> updates;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--check") {
      cmd = "check";
    } else if (arg == "--diff") {
      cmd = "diff";
    } else if (arg == "--init") {
      cmd = "init";
    } else if (arg == "--sync") {
      cmd = "sync";
    } else if (arg == "--get") {
      cmd = "get";
    } else if (arg == "--backups") {
      cmd = "backups";
    } else if (arg == "--restore" && i + 1 < argc) {
      cmd = "restore";
      restore_name = argv[++i];
    } else if (arg == "--set" && i + 1 < argc) {
      cmd = "set";
      const std::string kv = argv[++i];
      const std::size_t eq = kv.find('=');
      if (eq == std::string::npos || eq == 0) {
        std::fprintf(stderr, "invalid --set argument (expected key=value): %s\n", kv.c_str());
        return 2;
      }
      updates.emplace_back(kv.substr(0, eq), kv.substr(eq + 1));
    } else if (arg == "--target" && i + 1 < argc) {
      target = tools::expand_home(argv[++i]);
    } else if (arg == "--template" && i + 1 < argc) {
      templ = tools::expand_home(argv[++i]);
    } else if (arg == "--backup-dir" && i + 1 < argc) {
      backup_dir = tools::expand_home(argv[++i]);
    } else if (arg == "--json") {
      json_out = true;
    } else if (arg == "--force") {
      force = true;
    } else if (arg == "-h" || arg == "--help") {
      std::printf(
        "Usage: param_check [--check|--diff|--init|--sync|--set k=v|--get|--backups|--restore "
        "name]\n"
        "                   [--target <path>] [--template <path>] [--backup-dir <dir>] "
        "[--json] [--force]\n");
      return 0;
    }
  }

  if (cmd == "check" || cmd == "diff") {
    const auto rep = modules::param_store::validate_against_template(target, templ);
    if (json_out) {
      std::printf("%s\n", rep.to_json().c_str());
    } else if (rep.ok) {
      std::printf("OK: %s\n", target.c_str());
    } else {
      std::fprintf(stderr, "%s", rep.to_human_string().c_str());
    }
    return rep.ok ? 0 : 1;
  }

  if (cmd == "init") {
    const auto res =
      modules::param_store::init_from_template(target, templ, force, backup_dir);
    if (json_out) {
      std::printf("%s\n", res.to_json().c_str());
    } else if (res.ok) {
      std::printf("Initialized: %s\n", target.c_str());
    } else {
      std::fprintf(stderr, "%s\n", res.error.c_str());
    }
    return res.ok ? 0 : 1;
  }

  if (cmd == "sync") {
    const auto res = modules::param_store::sync_missing_keys_safely(target, templ, backup_dir);
    if (json_out) {
      std::printf("%s\n", res.to_json().c_str());
    } else if (res.ok) {
      std::printf("Synced: %s\n", target.c_str());
    } else {
      std::fprintf(stderr, "%s\n", res.error.c_str());
    }
    return res.ok ? 0 : 1;
  }

  if (cmd == "set") {
    const auto res =
      modules::param_store::patch_keys_safely(target, templ, updates, backup_dir);
    if (json_out) {
      std::printf("%s\n", res.to_json().c_str());
    } else if (res.ok) {
      std::printf("Updated: %s\n", target.c_str());
    } else {
      std::fprintf(stderr, "%s\n", res.error.c_str());
    }
    return res.ok ? 0 : 1;
  }

  if (cmd == "get") {
    std::ifstream ifs(target);
    if (!ifs.is_open()) {
      std::fprintf(stderr, "Cannot open target file: %s\n", target.c_str());
      return 1;
    }
    std::string content(
      (std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    std::fwrite(content.data(), 1, content.size(), stdout);
    return 0;
  }

  if (cmd == "backups") {
    const auto list = modules::param_store::list_backups(backup_dir);
    if (json_out) {
      std::printf("{\"ok\":true,\"backups\":[");
      for (std::size_t i = 0; i < list.size(); ++i) {
        if (i > 0) std::printf(",");
        std::printf("\"%s\"", list[i].c_str());
      }
      std::printf("]}\n");
    } else {
      for (const auto & name : list) {
        std::printf("%s\n", name.c_str());
      }
    }
    return 0;
  }

  if (cmd == "restore") {
    const auto res =
      modules::param_store::restore_backup(target, templ, restore_name, backup_dir);
    if (json_out) {
      std::printf("%s\n", res.to_json().c_str());
    } else if (res.ok) {
      std::printf("Restored: %s -> %s\n", restore_name.c_str(), target.c_str());
    } else {
      std::fprintf(stderr, "%s\n", res.error.c_str());
    }
    return res.ok ? 0 : 1;
  }

  return 2;
}
