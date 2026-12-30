#ifndef MODULES_PARAMS_PARAM_STORE_HPP
#define MODULES_PARAMS_PARAM_STORE_HPP

#include <cstddef>
#include <string>
#include <utility>
#include <vector>

namespace modules::param_store
{

struct ValidationReport
{
  bool ok = false;
  std::string error;
  std::vector<std::string> missing_keys;
  std::vector<std::string> unknown_keys;
  std::vector<std::string> type_errors;

  std::string to_human_string() const;
  std::string to_json() const;
};

struct OpResult
{
  bool ok = false;
  std::string error;
  std::string backup_path;
  ValidationReport validation;

  std::string to_json() const;
};

/// 严格零兜底校验：检查文件存在性、YAML 语法、缺失键、未知/拼错键、类型与矩阵维度。
ValidationReport validate_against_template(
  const std::string & target_path, const std::string & template_path);

/// 将 YAML 文本中多个点分键的值做局部保注释替换，并经过
/// flock -> 临时文件 -> 严格校验 -> 时间戳备份 -> fsync -> rename 原子落盘。
OpResult patch_keys_safely(
  const std::string & target_path, const std::string & template_path,
  const std::vector<std::pair<std::string, std::string>> & updates,
  const std::string & backup_dir, std::size_t max_backups = 20);

/// 保留原文件所有已有行与注释，仅提取模板中缺失键追加到文末，
/// 并经过同样的 flock -> 校验 -> 备份 -> fsync -> rename 原子落盘。
OpResult sync_missing_keys_safely(
  const std::string & target_path, const std::string & template_path,
  const std::string & backup_dir, std::size_t max_backups = 20);

/// 从仓库模板初始化目标车端参数文件。若目标已存在且 force=false 则拒绝覆盖。
OpResult init_from_template(
  const std::string & target_path, const std::string & template_path, bool force,
  const std::string & backup_dir, std::size_t max_backups = 20);

/// 列出备份目录中的历史时间戳备份（按名称倒序，最新在前）。
std::vector<std::string> list_backups(const std::string & backup_dir);

/// 校验并恢复指定历史备份文件，恢复前对现网文件再留一份备份。
OpResult restore_backup(
  const std::string & target_path, const std::string & template_path,
  const std::string & backup_name, const std::string & backup_dir,
  std::size_t max_backups = 20);

}  // namespace modules::param_store

#endif  // MODULES_PARAMS_PARAM_STORE_HPP
