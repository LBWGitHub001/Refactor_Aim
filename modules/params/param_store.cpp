#include "modules/params/param_store.hpp"

#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <sstream>

namespace modules::param_store
{
namespace
{
namespace fs = std::filesystem;

std::string json_escape(const std::string & s)
{
  std::string out;
  out.reserve(s.size() + 8);
  for (char c : s) {
    switch (c) {
      case '\"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\b': out += "\\b"; break;
      case '\f': out += "\\f"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default: out.push_back(c); break;
    }
  }
  return out;
}

std::string json_str_array(const std::vector<std::string> & arr)
{
  std::string out = "[";
  for (std::size_t i = 0; i < arr.size(); ++i) {
    if (i > 0) out += ",";
    out += "\"" + json_escape(arr[i]) + "\"";
  }
  out += "]";
  return out;
}

std::string now_timestamp_compact()
{
  using clock = std::chrono::system_clock;
  const std::time_t t = clock::to_time_t(clock::now());
  std::tm tm{};
#if defined(_WIN32)
  localtime_s(&tm, &t);
#else
  localtime_r(&t, &tm);
#endif
  char buf[32];
  std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", &tm);
  return buf;
}

std::string today_iso()
{
  using clock = std::chrono::system_clock;
  const std::time_t t = clock::to_time_t(clock::now());
  std::tm tm{};
#if defined(_WIN32)
  localtime_s(&tm, &t);
#else
  localtime_r(&t, &tm);
#endif
  char buf[16];
  std::strftime(buf, sizeof(buf), "%Y-%m-%d", &tm);
  return buf;
}

std::string trim(const std::string & s)
{
  std::size_t b = 0;
  while (b < s.size() && std::isspace(static_cast<unsigned char>(s[b]))) ++b;
  std::size_t e = s.size();
  while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1]))) --e;
  return s.substr(b, e - b);
}

enum class ScalarKind
{
  kBool,
  kNumber,
  kString,
  kNull,
};

ScalarKind detect_scalar_kind(const YAML::Node & node)
{
  const std::string raw = node.Scalar();
  if (raw.empty() || raw == "null" || raw == "~") return ScalarKind::kNull;
  // yaml-cpp 对显式引号字符串会打 "!" tag
  if (node.Tag() == "!") return ScalarKind::kString;
  bool b = false;
  if (YAML::convert<bool>::decode(node, b) &&
      (raw == "true" || raw == "false" || raw == "True" || raw == "False" || raw == "TRUE" ||
       raw == "FALSE")) {
    return ScalarKind::kBool;
  }
  double d = 0.0;
  if (YAML::convert<double>::decode(node, d)) {
    return ScalarKind::kNumber;
  }
  return ScalarKind::kString;
}

std::string kind_name(ScalarKind k)
{
  switch (k) {
    case ScalarKind::kBool: return "bool";
    case ScalarKind::kNumber: return "number";
    case ScalarKind::kString: return "string";
    case ScalarKind::kNull: return "null";
  }
  return "unknown";
}

void flatten_yaml(
  const YAML::Node & node, const std::string & prefix, std::map<std::string, YAML::Node> & out)
{
  if (node.IsMap()) {
    for (const auto & kv : node) {
      const std::string k = kv.first.as<std::string>();
      const std::string full = prefix.empty() ? k : (prefix + "." + k);
      flatten_yaml(kv.second, full, out);
    }
    return;
  }
  if (!prefix.empty()) {
    out[prefix] = node;
  }
}

void check_vector_constraints(
  const std::string & key, const YAML::Node & node, std::vector<std::string> & errors)
{
  if (!node.IsSequence()) return;
  const std::size_t n = node.size();
  for (std::size_t i = 0; i < n; ++i) {
    double v = 0.0;
    if (!node[i].IsScalar() || !YAML::convert<double>::decode(node[i], v) || !std::isfinite(v)) {
      errors.push_back(key + ": element [" + std::to_string(i) + "] is not a finite number");
      return;
    }
  }
  auto require_eq = [&](std::size_t expect) {
    if (n != expect) {
      errors.push_back(
        key + ": expected length " + std::to_string(expect) + ", got " + std::to_string(n));
    }
  };
  if (key == "R_gimbal2imubody" || key == "camera_matrix" || key == "R_camera2gimbal") {
    require_eq(9);
  } else if (key == "t_camera2gimbal") {
    require_eq(3);
  } else if (key == "distort_coeffs") {
    if (n < 5) {
      errors.push_back(key + ": expected length >= 5, got " + std::to_string(n));
    }
  } else if (
    key == "Q_yaw" || key == "Q_pitch" || key == "ballistics_x_range" ||
    key == "ballistics_y_range") {
    require_eq(2);
  } else if (key == "R_yaw" || key == "R_pitch") {
    require_eq(1);
  } else if (key.size() > 3 && key.compare(key.size() - 3, 3, ".p0") == 0) {
    require_eq(15);
  }
}

bool read_file_lines(const std::string & path, std::vector<std::string> & lines)
{
  std::ifstream ifs(path);
  if (!ifs.is_open()) return false;
  lines.clear();
  std::string line;
  while (std::getline(ifs, line)) {
    lines.push_back(line);
  }
  return true;
}

std::string read_file_all(const std::string & path)
{
  std::ifstream ifs(path);
  if (!ifs.is_open()) return {};
  return std::string(std::istreambuf_iterator<char>(ifs), std::istreambuf_iterator<char>());
}

int leading_spaces(const std::string & line)
{
  int n = 0;
  while (n < static_cast<int>(line.size()) && line[static_cast<std::size_t>(n)] == ' ') ++n;
  return n;
}

/// 在不进入引号的前提下查找行尾 `#` 注释的起始位置。
std::size_t find_inline_comment(const std::string & line, std::size_t start)
{
  bool in_single = false;
  bool in_double = false;
  for (std::size_t i = start; i < line.size(); ++i) {
    const char c = line[i];
    if (c == '\'' && !in_double) {
      in_single = !in_single;
    } else if (c == '\"' && !in_single && (i == 0 || line[i - 1] != '\\')) {
      in_double = !in_double;
    } else if (c == '#' && !in_single && !in_double) {
      if (i > start && std::isspace(static_cast<unsigned char>(line[i - 1]))) {
        return i;
      }
    }
  }
  return std::string::npos;
}

/// 解析一行是否为 `key: ...`（排除注释、空行、列表项）。
bool parse_yaml_key_line(
  const std::string & line, int & indent_out, std::string & key_out, std::size_t & colon_pos_out)
{
  const int indent = leading_spaces(line);
  if (indent >= static_cast<int>(line.size())) return false;
  if (line[static_cast<std::size_t>(indent)] == '#' ||
      line[static_cast<std::size_t>(indent)] == '-') {
    return false;
  }
  const std::size_t colon = line.find(':', static_cast<std::size_t>(indent));
  if (colon == std::string::npos) return false;
  // 要求 `:` 后是行尾或空白字符，避免把 URL 等当键
  if (colon + 1 < line.size() && !std::isspace(static_cast<unsigned char>(line[colon + 1]))) {
    return false;
  }
  const std::string key = trim(line.substr(static_cast<std::size_t>(indent), colon - indent));
  if (key.empty()) return false;
  indent_out = indent;
  key_out = key;
  colon_pos_out = colon;
  return true;
}

/// 对已有 YAML 文本逐行替换目标点分键的值，保留中文注释与单行数组格式。
void apply_inplace_patches(
  std::vector<std::string> & lines,
  const std::map<std::string, std::string> & update_map,
  std::set<std::string> & applied_keys)
{
  std::vector<std::pair<int, std::string>> stack;
  for (std::string & line : lines) {
    int indent = 0;
    std::string key;
    std::size_t colon = 0;
    if (!parse_yaml_key_line(line, indent, key, colon)) continue;

    while (!stack.empty() && stack.back().first >= indent) {
      stack.pop_back();
    }
    std::string full_key;
    for (const auto & item : stack) {
      full_key += item.second + ".";
    }
    full_key += key;

    const auto it = update_map.find(full_key);
    if (it != update_map.end()) {
      const std::size_t after_colon = colon + 1;
      const std::size_t comment_pos = find_inline_comment(line, after_colon);
      std::string new_line = line.substr(0, colon + 1) + " " + it->second;
      if (comment_pos != std::string::npos) {
        std::size_t pad_start = comment_pos;
        while (pad_start > after_colon &&
               std::isspace(static_cast<unsigned char>(line[pad_start - 1]))) {
          --pad_start;
        }
        new_line += line.substr(pad_start, comment_pos - pad_start);
        new_line += line.substr(comment_pos);
      }
      line = new_line;
      applied_keys.insert(full_key);
    }

    stack.emplace_back(indent, key);
  }
}

struct FileLock
{
  int fd = -1;
  explicit FileLock(const std::string & lock_path)
  {
    std::error_code ec;
    fs::create_directories(fs::path(lock_path).parent_path(), ec);
    fd = ::open(lock_path.c_str(), O_CREAT | O_RDWR, 0644);
    if (fd >= 0) {
      ::flock(fd, LOCK_EX);
    }
  }
  ~FileLock()
  {
    if (fd >= 0) {
      ::flock(fd, LOCK_UN);
      ::close(fd);
    }
  }
  FileLock(const FileLock &) = delete;
  FileLock & operator=(const FileLock &) = delete;
};

bool write_temp_and_fsync(const std::string & tmp_path, const std::string & content)
{
  const int fd = ::open(tmp_path.c_str(), O_CREAT | O_WRONLY | O_TRUNC, 0644);
  if (fd < 0) return false;
  const char * ptr = content.data();
  std::size_t left = content.size();
  while (left > 0) {
    const ssize_t n = ::write(fd, ptr, left);
    if (n <= 0) {
      ::close(fd);
      return false;
    }
    ptr += n;
    left -= static_cast<std::size_t>(n);
  }
  ::fsync(fd);
  ::close(fd);
  return true;
}

std::string make_backup(
  const std::string & target_path, const std::string & backup_dir, std::size_t max_backups)
{
  std::error_code ec;
  if (!fs::exists(target_path, ec)) return {};
  fs::create_directories(backup_dir, ec);
  if (ec) return {};

  const std::string stamp = now_timestamp_compact();
  fs::path bak = fs::path(backup_dir) / ("robot." + stamp + ".yaml");
  int seq = 1;
  while (fs::exists(bak, ec)) {
    bak = fs::path(backup_dir) / ("robot." + stamp + "_" + std::to_string(seq++) + ".yaml");
  }
  fs::copy_file(target_path, bak, fs::copy_options::overwrite_existing, ec);
  if (ec) return {};

  if (max_backups > 0) {
    std::vector<std::string> all = list_backups(backup_dir);
    for (std::size_t i = max_backups; i < all.size(); ++i) {
      fs::remove(fs::path(backup_dir) / all[i], ec);
    }
  }
  return bak.string();
}

/// 从模板文本中提取缺失键（带其原始行和直接注释）。
std::string extract_missing_snippet(
  const std::vector<std::string> & tpl_lines, const std::set<std::string> & missing_set)
{
  std::ostringstream out;
  std::vector<std::pair<int, std::string>> stack;
  std::set<std::string> emitted_headers;

  for (const std::string & line : tpl_lines) {
    int indent = 0;
    std::string key;
    std::size_t colon = 0;
    if (!parse_yaml_key_line(line, indent, key, colon)) continue;

    while (!stack.empty() && stack.back().first >= indent) {
      stack.pop_back();
    }
    std::string full_key;
    for (const auto & item : stack) {
      full_key += item.second + ".";
    }
    full_key += key;

    if (missing_set.count(full_key) != 0) {
      // 确保父级容器行只输出一次
      std::string prefix;
      for (const auto & item : stack) {
        prefix = prefix.empty() ? item.second : (prefix + "." + item.second);
        if (emitted_headers.insert(prefix).second) {
          out << std::string(static_cast<std::size_t>(item.first), ' ') << item.second << ":\n";
        }
      }
      out << line << "\n";
    }
    stack.emplace_back(indent, key);
  }
  return out.str();
}

}  // namespace

std::string ValidationReport::to_human_string() const
{
  if (ok) return "OK";
  std::ostringstream ss;
  if (!error.empty()) ss << error << "\n";
  if (!missing_keys.empty()) {
    ss << "Missing keys (" << missing_keys.size() << "):\n";
    for (const auto & k : missing_keys) ss << "  - " << k << "\n";
  }
  if (!unknown_keys.empty()) {
    ss << "Unknown/obsolete keys (" << unknown_keys.size() << "):\n";
    for (const auto & k : unknown_keys) ss << "  - " << k << "\n";
  }
  if (!type_errors.empty()) {
    ss << "Type/dimension errors (" << type_errors.size() << "):\n";
    for (const auto & e : type_errors) ss << "  - " << e << "\n";
  }
  return ss.str();
}

std::string ValidationReport::to_json() const
{
  std::ostringstream ss;
  ss << "{"
     << "\"ok\":" << (ok ? "true" : "false") << ","
     << "\"error\":\"" << json_escape(error) << "\","
     << "\"missing_keys\":" << json_str_array(missing_keys) << ","
     << "\"unknown_keys\":" << json_str_array(unknown_keys) << ","
     << "\"type_errors\":" << json_str_array(type_errors) << "}";
  return ss.str();
}

std::string OpResult::to_json() const
{
  std::ostringstream ss;
  ss << "{"
     << "\"ok\":" << (ok ? "true" : "false") << ","
     << "\"error\":\"" << json_escape(error) << "\","
     << "\"backup_path\":\"" << json_escape(backup_path) << "\","
     << "\"validation\":" << validation.to_json() << "}";
  return ss.str();
}

ValidationReport validate_against_template(
  const std::string & target_path, const std::string & template_path)
{
  ValidationReport rep;
  std::error_code ec;
  if (!fs::exists(template_path, ec)) {
    rep.error = "Template file not found: " + template_path;
    return rep;
  }
  if (!fs::exists(target_path, ec)) {
    rep.error = "Robot config file not found: " + target_path + " (Run: omniscope param init)";
    return rep;
  }

  YAML::Node tpl_root;
  YAML::Node tgt_root;
  try {
    tpl_root = YAML::LoadFile(template_path);
  } catch (const std::exception & e) {
    rep.error = std::string("Failed to parse template YAML: ") + e.what();
    return rep;
  }
  try {
    tgt_root = YAML::LoadFile(target_path);
  } catch (const std::exception & e) {
    rep.error = std::string("Failed to parse target YAML: ") + e.what();
    return rep;
  }

  if (!tpl_root.IsMap()) {
    rep.error = "Template YAML root must be a map: " + template_path;
    return rep;
  }
  if (!tgt_root.IsMap()) {
    rep.error = "Target YAML root must be a map: " + target_path;
    return rep;
  }

  std::map<std::string, YAML::Node> tpl_map;
  std::map<std::string, YAML::Node> tgt_map;
  flatten_yaml(tpl_root, "", tpl_map);
  flatten_yaml(tgt_root, "", tgt_map);

  for (const auto & [key, tpl_node] : tpl_map) {
    const auto it = tgt_map.find(key);
    if (it == tgt_map.end()) {
      rep.missing_keys.push_back(key);
      continue;
    }
    const YAML::Node & tgt_node = it->second;
    if (tpl_node.IsSequence()) {
      if (!tgt_node.IsSequence()) {
        rep.type_errors.push_back(key + ": expected sequence");
      } else {
        check_vector_constraints(key, tgt_node, rep.type_errors);
      }
    } else if (tpl_node.IsScalar()) {
      if (!tgt_node.IsScalar()) {
        rep.type_errors.push_back(key + ": expected scalar");
      } else {
        const ScalarKind tk = detect_scalar_kind(tpl_node);
        const ScalarKind vk = detect_scalar_kind(tgt_node);
        if (tk != vk && !(tk == ScalarKind::kNumber && vk == ScalarKind::kNumber)) {
          rep.type_errors.push_back(
            key + ": expected " + kind_name(tk) + ", got " + kind_name(vk));
        } else if (tk == ScalarKind::kNumber) {
          double d = 0.0;
          if (!YAML::convert<double>::decode(tgt_node, d) || !std::isfinite(d)) {
            rep.type_errors.push_back(key + ": non-finite numeric value");
          }
        }
      }
    }
  }

  for (const auto & [key, _] : tgt_map) {
    if (tpl_map.find(key) == tpl_map.end()) {
      rep.unknown_keys.push_back(key);
    }
  }

  rep.ok = rep.error.empty() && rep.missing_keys.empty() && rep.unknown_keys.empty() &&
           rep.type_errors.empty();
  return rep;
}

OpResult patch_keys_safely(
  const std::string & target_path, const std::string & template_path,
  const std::vector<std::pair<std::string, std::string>> & updates,
  const std::string & backup_dir, std::size_t max_backups)
{
  OpResult res;
  if (updates.empty()) {
    res.validation = validate_against_template(target_path, template_path);
    res.ok = res.validation.ok;
    res.error = res.validation.error;
    return res;
  }

  FileLock lock(target_path + ".lock");
  std::vector<std::string> lines;
  if (!read_file_lines(target_path, lines)) {
    res.error = "Cannot read target file: " + target_path;
    return res;
  }

  std::map<std::string, std::string> update_map;
  for (const auto & [k, v] : updates) {
    update_map[k] = v;
  }
  std::set<std::string> applied;
  apply_inplace_patches(lines, update_map, applied);

  for (const auto & [k, _] : update_map) {
    if (applied.count(k) == 0) {
      res.error = "Key not found in target file for in-place patch: " + k;
      return res;
    }
  }

  std::ostringstream content;
  for (const auto & line : lines) {
    content << line << "\n";
  }

  const fs::path tgt(target_path);
  const std::string tmp_path =
    (tgt.parent_path() / (".robot.yaml.tmp." + std::to_string(::getpid()))).string();
  if (!write_temp_and_fsync(tmp_path, content.str())) {
    res.error = "Failed to write temporary file: " + tmp_path;
    return res;
  }

  res.validation = validate_against_template(tmp_path, template_path);
  if (!res.validation.ok) {
    std::error_code ec;
    fs::remove(tmp_path, ec);
    res.error = "Validation failed after patch:\n" + res.validation.to_human_string();
    return res;
  }

  res.backup_path = make_backup(target_path, backup_dir, max_backups);
  std::error_code ec;
  fs::rename(tmp_path, target_path, ec);
  if (ec) {
    fs::remove(tmp_path, ec);
    res.error = "Atomic rename failed: " + ec.message();
    return res;
  }
  res.ok = true;
  return res;
}

OpResult sync_missing_keys_safely(
  const std::string & target_path, const std::string & template_path,
  const std::string & backup_dir, std::size_t max_backups)
{
  OpResult res;
  FileLock lock(target_path + ".lock");

  const ValidationReport before = validate_against_template(target_path, template_path);
  if (!before.error.empty()) {
    res.validation = before;
    res.error = before.error;
    return res;
  }
  if (before.missing_keys.empty()) {
    res.validation = before;
    res.ok = before.ok;
    if (!res.ok) res.error = before.to_human_string();
    return res;
  }

  std::vector<std::string> tpl_lines;
  if (!read_file_lines(template_path, tpl_lines)) {
    res.error = "Cannot read template file: " + template_path;
    return res;
  }
  const std::set<std::string> missing_set(before.missing_keys.begin(), before.missing_keys.end());
  const std::string snippet = extract_missing_snippet(tpl_lines, missing_set);
  std::string content = read_file_all(target_path);
  if (!content.empty() && content.back() != '\n') content.push_back('\n');
  content += "\n# === Synced from template (" + today_iso() + ") ===\n" + snippet;

  const fs::path tgt(target_path);
  const std::string tmp_path =
    (tgt.parent_path() / (".robot.yaml.tmp." + std::to_string(::getpid()))).string();
  if (!write_temp_and_fsync(tmp_path, content)) {
    res.error = "Failed to write temporary file: " + tmp_path;
    return res;
  }

  res.validation = validate_against_template(tmp_path, template_path);
  if (!res.validation.ok) {
    // 若仅因原文件中本就存在 unknown_keys 而校验未过，仍然保留错误信息拒绝覆盖
    std::error_code ec;
    fs::remove(tmp_path, ec);
    res.error = "Validation failed after sync:\n" + res.validation.to_human_string();
    return res;
  }

  res.backup_path = make_backup(target_path, backup_dir, max_backups);
  std::error_code ec;
  fs::rename(tmp_path, target_path, ec);
  if (ec) {
    fs::remove(tmp_path, ec);
    res.error = "Atomic rename failed: " + ec.message();
    return res;
  }
  res.ok = true;
  return res;
}

OpResult init_from_template(
  const std::string & target_path, const std::string & template_path, bool force,
  const std::string & backup_dir, std::size_t max_backups)
{
  OpResult res;
  FileLock lock(target_path + ".lock");
  std::error_code ec;
  if (!fs::exists(template_path, ec)) {
    res.error = "Template file not found: " + template_path;
    return res;
  }
  if (fs::exists(target_path, ec) && !force) {
    res.error = "Target already exists: " + target_path + " (use --force to overwrite)";
    return res;
  }

  fs::create_directories(fs::path(target_path).parent_path(), ec);
  const std::string content = read_file_all(template_path);
  const fs::path tgt(target_path);
  const std::string tmp_path =
    (tgt.parent_path() / (".robot.yaml.tmp." + std::to_string(::getpid()))).string();
  if (!write_temp_and_fsync(tmp_path, content)) {
    res.error = "Failed to write temporary file: " + tmp_path;
    return res;
  }

  res.validation = validate_against_template(tmp_path, template_path);
  if (!res.validation.ok) {
    fs::remove(tmp_path, ec);
    res.error = "Template validation failed:\n" + res.validation.to_human_string();
    return res;
  }

  if (fs::exists(target_path, ec)) {
    res.backup_path = make_backup(target_path, backup_dir, max_backups);
  }
  fs::rename(tmp_path, target_path, ec);
  if (ec) {
    fs::remove(tmp_path, ec);
    res.error = "Atomic rename failed: " + ec.message();
    return res;
  }
  res.ok = true;
  return res;
}

std::vector<std::string> list_backups(const std::string & backup_dir)
{
  std::vector<std::string> names;
  std::error_code ec;
  if (!fs::exists(backup_dir, ec) || !fs::is_directory(backup_dir, ec)) {
    return names;
  }
  for (const auto & entry : fs::directory_iterator(backup_dir, ec)) {
    if (!entry.is_regular_file(ec)) continue;
    const std::string name = entry.path().filename().string();
    if (name.rfind("robot.", 0) == 0 && entry.path().extension() == ".yaml") {
      names.push_back(name);
    }
  }
  std::sort(names.begin(), names.end(), std::greater<std::string>());
  return names;
}

OpResult restore_backup(
  const std::string & target_path, const std::string & template_path,
  const std::string & backup_name, const std::string & backup_dir, std::size_t max_backups)
{
  OpResult res;
  FileLock lock(target_path + ".lock");
  const fs::path src = fs::path(backup_dir) / backup_name;
  std::error_code ec;
  if (!fs::exists(src, ec)) {
    res.error = "Backup file not found: " + src.string();
    return res;
  }

  res.validation = validate_against_template(src.string(), template_path);
  if (!res.validation.ok) {
    res.error = "Backup failed validation:\n" + res.validation.to_human_string();
    return res;
  }

  const std::string content = read_file_all(src.string());
  const fs::path tgt(target_path);
  fs::create_directories(tgt.parent_path(), ec);
  const std::string tmp_path =
    (tgt.parent_path() / (".robot.yaml.tmp." + std::to_string(::getpid()))).string();
  if (!write_temp_and_fsync(tmp_path, content)) {
    res.error = "Failed to write temporary file: " + tmp_path;
    return res;
  }

  res.backup_path = make_backup(target_path, backup_dir, max_backups);
  fs::rename(tmp_path, target_path, ec);
  if (ec) {
    fs::remove(tmp_path, ec);
    res.error = "Atomic rename failed: " + ec.message();
    return res;
  }
  res.ok = true;
  return res;
}

}  // namespace modules::param_store
