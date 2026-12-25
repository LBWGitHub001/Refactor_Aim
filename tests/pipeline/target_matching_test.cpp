/// @file target_matching_test.cpp
/// @brief 装甲板联合匹配、代价/门限、拒止、兜底2D新息门限、PnP校验、纠偏与任意cwd路径测试。
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <list>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

#include "methods/tracker/solver/solver.hpp"
#include "methods/tracker/track_state.hpp"
#include "methods/tracker/tracker.hpp"
#include "modules/params/assemble.hpp"
#include "modules/params/param_table.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

namespace
{
constexpr double kPi = 3.14159265358979323846;
int g_fail = 0;

void check(bool ok, const char * what)
{
  if (!ok) {
    ++g_fail;
    std::printf("  [FAIL] %s\n", what);
  }
}

auto_aim::EkfParams make_ekf_params()
{
  auto_aim::EkfParams p{};
  p.q_xyz_acc_var = 15.0;
  p.q_yaw_acc_var = 48.0;
  p.r_yaw = 3.0e-5;
  p.r_pitch = 3.0e-5;
  p.r_dist_base = 1.4e-2;
  p.r_angle_base = 1.4e-1;
  p.imm_enabled = true;
  p.imm_q_jerk = 170.0;
  p.imm_q_xyz = 0.02;
  p.imm_q_yaw_ca = 48.0;
  p.imm_pi_cv = 0.96;
  p.imm_pi_ca = 0.955;
  p.imm_mu_cv = 0.6;
  p.imm_p0_accel = 20.0;
  p.imm_ca_tau = 0.30;
  p.imm_ca_tau_pred = 0.10;
  p.imm_huber_k = 2.7;
  p.imm_accel_retention = 1.0;
  p.blur_exposure_s = 0.006;
  p.blur_dist_k = 10.0;
  p.blur_dist_yaw_ratio = 0.4;
  p.blur_ang_k = 0.0020;
  return p;
}

Eigen::VectorXd normal_p0()
{
  Eigen::VectorXd p0(15);
  p0 << 0.25, 16, 0.25, 16, 0.25, 16, 0.4, 100, 0.004, 0.004, 0.004, 0.004, 0.010, 0.010, 0.010;
  return p0;
}

auto_aim::TrackParams make_track_params()
{
  auto_aim::TrackParams tp;
  tp.R_gimbal2imubody = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  tp.camera_matrix = {3575.79, 0.0, 720.0, 0.0, 3570.97, 540.0, 0.0, 0.0, 1.0};
  tp.distort_coeffs = {0.0, 0.0, 0.0, 0.0, 0.0};
  tp.R_camera2gimbal = {0, 0, 1, -1, 0, 0, 0, -1, 0};
  tp.t_camera2gimbal = {0.12, 0.0, 0.03};
  tp.min_detect_count = 3;
  tp.max_temp_lost_count = 15;
  tp.outpost_max_temp_lost_count = 75;
  tp.ekf = make_ekf_params();
  tp.outpost = {
    0.2765,
    3,
    {0.25, 16, 0.25, 16, 0.25, 16, 0.4, 100, 1.0e-4, 1.0e-4, 1.0e-4, 1.0e-4, 0, 0, 0}};
  tp.base = {
    0.3205,
    3,
    {0.25, 16, 0.25, 16, 0.25, 16, 0.4, 100, 1.0e-4, 1.0e-4, 1.0e-4, 1.0e-4, 0, 0, 0}};
  tp.normal = {
    0.2,
    4,
    {0.25, 16, 0.25, 16, 0.25, 16, 0.4, 100, 0.004, 0.004, 0.004, 0.004, 0.010, 0.010, 0.010}};
  return tp;
}

auto_aim::Armor make_armor(
  auto_aim::ArmorName name, double x, double y, double z, double yaw, float conf = 0.95f)
{
  const std::vector<cv::Point2f> kp = {{0, 0}, {10, 0}, {10, 20}, {0, 20}};
  auto_aim::Armor a(auto_aim::Color::red, name, conf, cv::Rect(0, 0, 10, 20), kp);
  a.xyz_in_world = {x, y, z};
  a.ypr_in_world = {tools::limit_rad(yaw), 0.26, 0.0};
  a.ypd_in_world = tools::xyz2ypd(a.xyz_in_world);
  a.type = auto_aim::ArmorType::small;
  a.priority = auto_aim::ArmorPriority::third;
  return a;
}

auto_aim::Armor make_armor_from_ypd(
  auto_aim::ArmorName name, double az, double el, double dist, double yaw, float conf = 0.95f)
{
  const Eigen::Vector3d xyz = tools::ypd2xyz({az, el, dist});
  return make_armor(name, xyz.x(), xyz.y(), xyz.z(), yaw, conf);
}

auto_aim::TrackState make_target_at(
  double cx, double cy, double cz, double yaw, double r, int armor_num, auto_aim::ArmorName name,
  bool converged)
{
  const double a0x = cx - r * std::cos(yaw);
  const double a0y = cy - r * std::sin(yaw);
  auto a0 = make_armor(name, a0x, a0y, cz, yaw);
  auto_aim::TrackState t(
    a0, std::chrono::steady_clock::now(), r, armor_num, normal_p0(), make_ekf_params());
  if (converged) {
    t.force_converged_for_test(20);
  }
  return t;
}

void test_chiral_dual_plate_4_and_3()
{
  std::printf("[Test 1] Dual-plate 1-to-1 chiral assignment & frame-level update_count\n");
  {
    auto t = make_target_at(4.0, 0.0, 0.1, 0.55, 0.22, 4, auto_aim::ArmorName::three, true);
    const auto xyza = t.armor_xyza_list();
    auto a_right = make_armor(
      auto_aim::ArmorName::three, xyza[0][0], xyza[0][1], xyza[0][2], xyza[0][3]);
    auto a_left = make_armor(
      auto_aim::ArmorName::three, xyza[3][0], xyza[3][1], xyza[3][2], xyza[3][3]);
    const int uc_before = t.track_debug_state().update_count;
    t.predict(0.01);
    const bool ok = t.update({&a_right, &a_left});
    const auto & ids = t.last_matched_ids();
    check(ok && ids.size() == 2 && ids[0] != ids[1], "4板双板应返回2个互斥ID");
    check(
      (ids[0] == 0 && ids[1] == 3) || (ids[0] == 3 && ids[1] == 0),
      "4板双板应精确分配到 (id3, id0)");
    check(
      t.track_debug_state().update_count == uc_before + 1,
      "双板同帧更新 update_count_ 只应递增 1 次");
    check(t.last_id == 0, "双板应按最高 SNR(最小 facing_err=id0) 优先更新并记为 last_id");
  }

  {
    auto t = make_target_at(4.5, 0.0, 0.1, 0.65, 0.2765, 3, auto_aim::ArmorName::outpost, true);
    const auto xyza = t.armor_xyza_list();
    auto a_right = make_armor(
      auto_aim::ArmorName::outpost, xyza[0][0], xyza[0][1], xyza[0][2], xyza[0][3]);
    auto a_left = make_armor(
      auto_aim::ArmorName::outpost, xyza[2][0], xyza[2][1], xyza[2][2], xyza[2][3]);
    t.predict(0.01);
    const bool ok = t.update({&a_left, &a_right});
    const auto & ids = t.last_matched_ids();
    check(ok && ids.size() == 2 && ids[0] != ids[1], "3板双板应返回2个互斥ID");
    check(
      (ids[0] == 0 && ids[1] == 2) || (ids[0] == 2 && ids[1] == 0),
      "3板双板应精确分配到 (id2, id0)");
  }

  {
    auto t = make_target_at(
      -4.0, 0.0, 0.1, tools::limit_rad(kPi + 0.55), 0.22, 4, auto_aim::ArmorName::three, true);
    const auto xyza = t.armor_xyza_list();
    auto a_right = make_armor(
      auto_aim::ArmorName::three, xyza[0][0], xyza[0][1], xyza[0][2], xyza[0][3]);
    auto a_left = make_armor(
      auto_aim::ArmorName::three, xyza[3][0], xyza[3][1], xyza[3][2], xyza[3][3]);
    t.predict(0.01);
    const bool ok = t.update({&a_right, &a_left});
    const auto & ids = t.last_matched_ids();
    check(ok && ids.size() == 2 && ids[0] != ids[1], "+-pi跨界双板应返回2个互斥ID");
    check(
      (ids[0] == 0 && ids[1] == 3) || (ids[0] == 3 && ids[1] == 0),
      "+-pi跨界双板应精确分配到 (id3, id0)");
  }
}

void test_dedup_and_max_two()
{
  std::printf("[Test 2] Duplicate box deduplication (blur-immune) & >=3 armors capped at 2\n");
  {
    auto t = make_target_at(4.0, 0.0, 0.1, 0.0, 0.22, 4, auto_aim::ArmorName::three, true);
    const auto xyza = t.armor_xyza_list();
    auto a1 = make_armor(
      auto_aim::ArmorName::three, xyza[0][0], xyza[0][1], xyza[0][2], xyza[0][3], 0.90f);
    const auto ypd0 = tools::xyz2ypd(xyza[0].head<3>());
    auto a2 = make_armor_from_ypd(
      auto_aim::ArmorName::three, ypd0[0] + 0.015, ypd0[1], ypd0[2] + 0.8, xyza[0][3], 0.98f);
    t.predict(0.01);
    const bool ok = t.update({&a1, &a2});
    check(
      ok && t.last_matched_ids().size() == 1 && t.last_matched_ids()[0] == 0,
      "模糊测距放大重复框仍应按预测距离去重保留单板 id=0");
  }

  {
    auto t = make_target_at(4.0, 0.0, 0.1, 0.55, 0.22, 4, auto_aim::ArmorName::three, true);
    const auto xyza = t.armor_xyza_list();
    auto a0 = make_armor(
      auto_aim::ArmorName::three, xyza[0][0], xyza[0][1], xyza[0][2], xyza[0][3]);
    auto a3 = make_armor(
      auto_aim::ArmorName::three, xyza[3][0], xyza[3][1], xyza[3][2], xyza[3][3]);
    auto a_noise = make_armor(
      auto_aim::ArmorName::three, xyza[0][0] + 0.1, xyza[0][1] - 0.30, xyza[0][2], xyza[0][3]);
    t.predict(0.01);
    const bool ok = t.update({&a0, &a3, &a_noise});
    const auto & ids = t.last_matched_ids();
    check(ok && ids.size() == 2 && ids[0] != ids[1], "3板输入最多取2块互斥板");
    check(
      (ids[0] == 0 && ids[1] == 3) || (ids[0] == 3 && ids[1] == 0),
      "3板输入应选出本车最优手性对 (id3, id0)");
  }
}

void test_staged_facing_and_ba_flip_and_rejection()
{
  std::printf("[Test 3] Isolated facing_hard_gate=1.60, BA flip (#460), and rejection gate\n");

  {
    auto t = make_target_at(4.068, -0.338, 0.153, 0.435, 0.201, 4, auto_aim::ArmorName::four, false);
    auto a_left = make_armor_from_ypd(auto_aim::ArmorName::three, -0.1077, 0.04, 4.1613, 0.619);
    auto a_right = make_armor_from_ypd(auto_aim::ArmorName::three, -0.1804, 0.0333, 4.9906, 0.650);
    t.predict(0.0124);
    const bool ok = t.update({&a_left, &a_right});
    const auto & ids = t.last_matched_ids();
    check(
      ok && ids.size() == 2 && ((ids[0] == 0 && ids[1] == 1) || (ids[0] == 1 && ids[1] == 0)),
      "未收敛期 #36115 应保留 facing_err=114.5deg 的 id=1 并互斥匹配 (0,1)");
  }

  {
    auto t = make_target_at(5.0, 0.0, 0.14, 1.75 - kPi, 0.20, 4, auto_aim::ArmorName::three, true);
    const auto xyza = t.armor_xyza_list();
    auto a_back = make_armor(
      auto_aim::ArmorName::three, xyza[2][0], xyza[2][1], xyza[2][2], xyza[2][3]);
    t.predict(0.01);
    const bool ok = t.update({&a_back});
    check(
      !ok || (t.last_matched_ids().size() == 1 && t.last_matched_ids()[0] != 2),
      "稳态 facing_err=1.75rad (>1.60) 即使位姿完全重合背板 id=2 也必须被硬剪枝");
  }

  {
    auto t = make_target_at(4.2, 2.5, 0.15, 1.303, 0.20, 4, auto_aim::ArmorName::three, true);
    const auto xyza = t.armor_xyza_list();
    const Eigen::Vector3d p3 = xyza[3].head<3>();
    auto a_flip =
      make_armor(auto_aim::ArmorName::three, p3.x(), p3.y() + 0.02, p3.z(), xyza[3][3] + 1.70);
    t.predict(0.01);
    const bool ok = t.update({&a_flip});
    check(
      ok && t.last_matched_ids().size() == 1 && t.last_matched_ids()[0] == 3,
      "单帧 BA 翻转 (lat<0.06m, yaw_err=1.70rad) 仍应稳选真板 id=3");
  }

  {
    auto t = make_target_at(4.0, 0.0, 0.1, 0.0, 0.20, 4, auto_aim::ArmorName::three, true);
    t.predict(0.01);
    const Eigen::VectorXd x_before = t.ekf_x();
    const int count_before = t.track_debug_state().update_count;
    auto a_far = make_armor(auto_aim::ArmorName::three, 4.0, 1.2, 0.1, 0.0);
    const bool ok = t.update({&a_far});
    check(!ok, "稳态超大视线偏差应被拒止并返回 false");
    check((t.ekf_x() - x_before).norm() < 1e-12, "拒止时 EKF 状态不得被修改");
    check(t.track_debug_state().update_count == count_before, "拒止时 update_count 不得递增");
  }
}

void test_tracker_end_to_end()
{
  std::printf(
    "[Test 4] Tracker #3073 NIS reject, #36115 fallback, hijack guard, auto-correct, set_target\n");
  const auto params = make_track_params();
  auto_aim::Solver solver(params);
  solver.set_R_gimbal2world(Eigen::Quaterniond::Identity());
  auto t0 = std::chrono::steady_clock::now();

  auto make_solved_armor = [&](
                             auto_aim::ArmorName name, const Eigen::Vector3d & xyz_w, double yaw_w,
                             float conf = 0.95f) {
    auto pts = solver.reproject_armor(xyz_w, yaw_w, auto_aim::ArmorType::small, name);
    auto_aim::Armor a(auto_aim::Color::red, name, conf, cv::Rect(100, 100, 40, 40), pts);
    a.type = auto_aim::ArmorType::small;
    a.priority = auto_aim::ArmorPriority::third;
    a.center = cv::Point2f(720.0f, 540.0f);
    return a;
  };

  // A) #3073: 2D bearing Mahalanobis gate rejects 15 cm offset false 'four'
  {
    auto_aim::Tracker tracker(params, solver);
    const Eigen::Vector3d p_three_3073(4.5 - 0.2 * std::cos(-0.08), -0.2 * std::sin(-0.08), 0.15);
    for (int i = 0; i < 15; ++i) {
      auto tp = t0 + std::chrono::milliseconds(1000 + 12 * i);
      std::list<auto_aim::Armor> armors{
        make_solved_armor(auto_aim::ArmorName::three, p_three_3073, -0.08)};
      tracker.track(armors, tp);
    }
    check(tracker.state() == "tracking", "静止 three 应稳定 tracking");
    const Eigen::VectorXd x_before = tracker.current_target().ekf_x();
    auto tp = t0 + std::chrono::milliseconds(1000 + 12 * 15);
    std::list<auto_aim::Armor> armors{
      make_solved_armor(auto_aim::ArmorName::four, {4.3, 0.15, 0.15}, 0.20, 0.81f)};
    tracker.track(armors, tp);
    check(
      tracker.state() == "temp_lost",
      "静止靶 15cm 偏移小 yaw_err 假 four 应被 2D 视线新息门限拒止进 temp_lost");
    check(
      std::abs(tracker.current_target().ekf_x()[14] - x_before[14]) < 1e-12,
      "被拒止假 four 不得拉歪 h3");
  }

  // B) #36115 fallback
  {
    auto_aim::Tracker tracker(params, solver);
    auto tp0 = t0 + std::chrono::milliseconds(2000);
    std::list<auto_aim::Armor> init_a{
      make_solved_armor(auto_aim::ArmorName::four, {3.88, -0.41, 0.15}, 0.43)};
    tracker.track(init_a, tp0);
    auto tp1 = tp0 + std::chrono::milliseconds(12);
    auto a_l = make_solved_armor(auto_aim::ArmorName::three, {4.13, -0.45, 0.16}, 0.62);
    auto a_r = make_solved_armor(auto_aim::ArmorName::three, {4.90, -0.89, 0.16}, 0.65);
    std::list<auto_aim::Armor> dual{a_l, a_r};
    tracker.track(dual, tp1);
    const auto & ids = tracker.current_target().last_matched_ids();
    check(
      ids.size() == 2 && ((ids[0] == 0 && ids[1] == 1) || (ids[0] == 1 && ids[1] == 0)),
      "端到端 Tracker 兜底 #36115 应放行斜视第二板并精确互斥匹配 (0,1)");
  }

  // C) Hijack guard
  {
    auto_aim::Tracker tracker(params, solver);
    for (int i = 0; i < 8; ++i) {
      auto tp = t0 + std::chrono::milliseconds(3000 + 12 * i);
      std::list<auto_aim::Armor> armors{
        make_solved_armor(auto_aim::ArmorName::three, {4.3, 0.0, 0.15}, 0.0)};
      tracker.track(armors, tp);
    }
    for (int i = 0; i < 10; ++i) {
      auto tp = t0 + std::chrono::milliseconds(3000 + 12 * (8 + i));
      std::list<auto_aim::Armor> armors{
        make_solved_armor(auto_aim::ArmorName::four, {4.3, 0.0, 0.15}, 0.0, 0.95f)};
      tracker.track(armors, tp);
    }
    check(
      tracker.state() == "tracking",
      "已稳定建轨目标在 10 帧高置信度兜底期间应保持 tracking（防空过）");
    check(
      tracker.fallback_name_streak() == 10,
      "已稳定建轨目标应累计 10 帧 fallback_name_streak_ 而未触发改名");
    check(
      tracker.current_target().name == auto_aim::ArmorName::three,
      "已稳定建轨目标不得被 10 帧高置信度他车交错劫持改名");
  }

  // D) First-frame mis-classification auto-correction
  {
    auto_aim::Tracker tracker(params, solver);
    auto tp0 = t0 + std::chrono::milliseconds(4000);
    std::list<auto_aim::Armor> init_a{
      make_solved_armor(auto_aim::ArmorName::four, {4.3, 0.0, 0.15}, 0.0)};
    tracker.track(init_a, tp0);
    for (int i = 0; i < 10; ++i) {
      auto tp = t0 + std::chrono::milliseconds(4000 + 12 * (1 + i));
      std::list<auto_aim::Armor> armors{
        make_solved_armor(auto_aim::ArmorName::three, {4.3, 0.0, 0.15}, 0.0, 0.94f)};
      tracker.track(armors, tp);
    }
    check(
      tracker.current_target().name == auto_aim::ArmorName::three,
      "首帧误分类目标连续 10 帧高置信度兜底应自动纠偏回 three");
    check(
      tracker.primary_hit_count() >= 4, "自动纠偏后 primary_hit_count_ 应保持 >= 4 以防乒乓改名");
  }

  // E) set_target rejects degenerate PnP
  {
    auto_aim::Tracker tracker(params, solver);
    const std::vector<cv::Point2f> zero_kp = {{0, 0}, {0, 0}, {0, 0}, {0, 0}};
    auto_aim::Armor bad(
      auto_aim::Color::red, auto_aim::ArmorName::three, 0.95f, cv::Rect(0, 0, 0, 0), zero_kp);
    bad.type = auto_aim::ArmorType::small;
    bad.priority = auto_aim::ArmorPriority::third;
    std::list<auto_aim::Armor> armors{bad};
    auto targets = tracker.track(armors, t0 + std::chrono::milliseconds(5000));
    check(targets.empty() && tracker.state() == "lost", "set_target() 应拒绝退化/无效 PnP 观测");
  }
}

void test_yaml_arbitrary_cwd()
{
  std::printf("[Test 5] Arbitrary-cwd YAML loading via ParamTable + assemble_track\n");
  const auto yaml = tools::load(std::string(AUTO_AIM_SOURCE_DIR) + "/configs/sentry.yaml");
  const auto table = modules::ParamTable::from_yaml(yaml);
  const auto tp = modules::assemble_track(table);
  auto_aim::Solver solver(tp);
  auto_aim::Tracker tracker(tp, solver);
  check(tracker.state() == "lost", "任意 cwd 下应能从 ParamTable 构造 Solver/Tracker");
  check(tracker.ekf_params().imm_enabled, "sentry.yaml 应默认启用 IMM");
}

}  // namespace

int main()
{
  std::printf("== target_matching_test ==\n");
  test_chiral_dual_plate_4_and_3();
  test_dedup_and_max_two();
  test_staged_facing_and_ba_flip_and_rejection();
  test_tracker_end_to_end();
  test_yaml_arbitrary_cwd();
  std::printf("\n%s（失败项 %d）\n", g_fail == 0 ? "全部通过" : "存在失败", g_fail);
  return g_fail == 0 ? 0 : 1;
}
