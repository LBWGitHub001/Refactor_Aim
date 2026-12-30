#include <cassert>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

#include "modules/params/param_store.hpp"
#include "tools/yaml.hpp"

namespace fs = std::filesystem;

namespace
{
std::string read_all(const fs::path & p)
{
  std::ifstream ifs(p);
  return std::string((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
}

void write_all(const fs::path & p, const std::string & content)
{
  std::ofstream ofs(p, std::ios::trunc);
  ofs << content;
}
}  // namespace

int main()
{
  const fs::path dir = fs::temp_directory_path() / "test_param_store_suite";
  fs::remove_all(dir);
  fs::create_directories(dir);

  const fs::path tpl = tools::default_template_path();
  const fs::path target = dir / "robot.yaml";
  const fs::path backups = dir / "backups";

  // 1. 缺失文件拦截
  {
    const auto rep = modules::param_store::validate_against_template(target.string(), tpl.string());
    assert(!rep.ok);
    assert(rep.error.find("not found") != std::string::npos);
    std::printf("[PASS] missing file rejected\n");
  }

  // 2. 初始化与完整校验通过
  {
    const auto init_res =
      modules::param_store::init_from_template(target.string(), tpl.string(), false, backups.string());
    assert(init_res.ok);
    assert(fs::exists(target));
    const auto rep = modules::param_store::validate_against_template(target.string(), tpl.string());
    assert(rep.ok);
    std::printf("[PASS] init and validate template\n");
  }

  // 3. 局部替换保留中文注释与单行数组格式 + 生成备份
  {
    const auto res = modules::param_store::patch_keys_safely(
      target.string(), tpl.string(),
      {{"yaw_offset", "1.5"},
       {"camera_matrix", "[1000, 0, 640, 0, 1000, 360, 0, 0, 1]"}},
      backups.string(), 3);
    assert(res.ok);
    assert(!res.backup_path.empty());
    const std::string text = read_all(target);
    assert(text.find("yaw_offset: 1.5 # degree -2.5") != std::string::npos);
    assert(text.find("camera_matrix: [1000, 0, 640, 0, 1000, 360, 0, 0, 1]") != std::string::npos);
    assert(text.find("#####-----EKF参数-----#####") != std::string::npos);
    std::printf("[PASS] patch preserves comments and flow matrix\n");
  }

  // 4. 错误矩阵维度被拦截，现网文件不被破坏
  {
    const auto res = modules::param_store::patch_keys_safely(
      target.string(), tpl.string(), {{"camera_matrix", "[1, 2, 3]"}}, backups.string(), 3);
    assert(!res.ok);
    const std::string text = read_all(target);
    assert(text.find("camera_matrix: [1000, 0, 640, 0, 1000, 360, 0, 0, 1]") != std::string::npos);
    std::printf("[PASS] invalid matrix dimension rejected\n");
  }

  // 5. 拼错/未知键与缺失键拦截（严格零兜底）
  {
    const fs::path bad = dir / "bad.yaml";
    std::string text = read_all(target);
    const auto pos = text.find("yaw_offset:");
    assert(pos != std::string::npos);
    text.replace(pos, 11, "yaw_ofset:");
    write_all(bad, text);
    const auto rep = modules::param_store::validate_against_template(bad.string(), tpl.string());
    assert(!rep.ok);
    assert(rep.missing_keys.size() == 1 && rep.missing_keys[0] == "yaw_offset");
    assert(rep.unknown_keys.size() == 1 && rep.unknown_keys[0] == "yaw_ofset");
    std::printf("[PASS] missing and unknown/typo keys rejected\n");
  }

  // 6. sync 仅追加缺失键，保留原有注释
  {
    const fs::path tpl2 = dir / "tpl2.yaml";
    std::string t2 = read_all(tpl);
    t2 += "\ntest_new_key: 42 # 新参数注释\n";
    write_all(tpl2, t2);
    const auto res = modules::param_store::sync_missing_keys_safely(
      target.string(), tpl2.string(), backups.string(), 3);
    assert(res.ok);
    const std::string synced = read_all(target);
    assert(synced.find("Synced from template") != std::string::npos);
    assert(synced.find("test_new_key: 42 # 新参数注释") != std::string::npos);
    assert(synced.find("yaw_offset: 1.5 # degree -2.5") != std::string::npos);
    std::printf("[PASS] sync appends missing keys and preserves comments\n");
  }

  // 7. 备份恢复
  {
    const auto baks = modules::param_store::list_backups(backups.string());
    assert(!baks.empty());
    const auto res = modules::param_store::restore_backup(
      target.string(), tpl.string(), baks.back(), backups.string(), 3);
    assert(res.ok);
    const std::string restored = read_all(target);
    assert(restored.find("yaw_offset: 0.1 # degree -2.5") != std::string::npos);
    std::printf("[PASS] restore backup works\n");
  }

  fs::remove_all(dir);
  std::printf("All test_param_store checks PASSED\n");
  return 0;
}
