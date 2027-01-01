#include "calibrator.hpp"

#include <fmt/core.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <opencv2/core/eigen.hpp>
#include <sstream>

#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

namespace sp_calibration
{
namespace
{
constexpr double kMinParamDist = 0.08;
constexpr double kMinHandeyeAngleRad = 1.5 * CV_PI / 180.0;
constexpr double kAcceptHandeyeAngleRad = 5.0 * CV_PI / 180.0;
constexpr double kNeedX = 0.6;
constexpr double kNeedY = 0.6;
constexpr double kNeedSize = 0.35;
constexpr double kNeedSkew = 0.4;

double pdist(const cv::Point2f & a, const cv::Point2f & b)
{
  return cv::norm(a - b);
}

void outside_corners(
  const std::vector<cv::Point2f> & corners, cv::Size pattern_size, cv::Point2f & up_left,
  cv::Point2f & up_right, cv::Point2f & down_right, cv::Point2f & down_left)
{
  const int w = pattern_size.width;
  up_left = corners.front();
  up_right = corners[w - 1];
  down_right = corners.back();
  down_left = corners[corners.size() - w];
}

double quad_area(
  const cv::Point2f & up_left, const cv::Point2f & up_right, const cv::Point2f & down_right,
  const cv::Point2f & down_left)
{
  // 两个三角形的海伦公式，与 ROS camera_calibration 一致
  auto heron = [](const cv::Point2f & a, const cv::Point2f & b, const cv::Point2f & c) {
    const double ab = pdist(a, b);
    const double bc = pdist(b, c);
    const double ca = pdist(c, a);
    const double s = 0.5 * (ab + bc + ca);
    const double v = s * (s - ab) * (s - bc) * (s - ca);
    return v > 0 ? std::sqrt(v) : 0.0;
  };
  return heron(up_left, up_right, down_right) + heron(up_left, down_left, down_right);
}

double corner_angle_from_right(
  const cv::Point2f & a, const cv::Point2f & b, const cv::Point2f & c)
{
  const cv::Point2f ab = a - b;
  const cv::Point2f cb = c - b;
  const double na = cv::norm(ab);
  const double nc = cv::norm(cb);
  if (na < 1e-6 || nc < 1e-6) return 0.0;
  const double cosv = std::clamp((ab.dot(cb)) / (na * nc), -1.0, 1.0);
  return std::abs(std::acos(cosv) - CV_PI / 2.0);
}

std::string format_flow(const cv::Mat & m)
{
  std::ostringstream ss;
  ss << "[";
  const int n = m.rows * m.cols;
  const double * p = m.ptr<double>();
  for (int i = 0; i < n; i++) {
    if (i) ss << ", ";
    ss << fmt::format("{:.16g}", p[i]);
  }
  ss << "]";
  return ss.str();
}

}  // namespace

std::string Calibrator::now_local_string()
{
  using clock = std::chrono::system_clock;
  const auto t = clock::to_time_t(clock::now());
  std::tm tm{};
#if defined(_WIN32)
  localtime_s(&tm, &t);
#else
  localtime_r(&t, &tm);
#endif
  char buf[32];
  std::strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &tm);
  return buf;
}

std::string Calibrator::resolve_result_path()
{
  namespace fs = std::filesystem;
  const fs::path rel = kResultRel;
  auto try_dir = [&](const fs::path & root) -> std::string {
    const auto cand = root / rel;
    if (fs::exists(cand) || fs::exists(root / "calibration") || fs::exists(root / "CMakeLists.txt"))
      return cand.string();
    return {};
  };

  fs::path cur = fs::current_path();
  for (int i = 0; i < 6; i++) {
    auto hit = try_dir(cur);
    if (!hit.empty()) {
      fs::create_directories(fs::path(hit).parent_path());
      return hit;
    }
    if (!cur.has_parent_path() || cur == cur.parent_path()) break;
    cur = cur.parent_path();
  }
  fs::create_directories(rel.parent_path());
  return rel.string();
}

Calibrator::Calibrator()
: pattern_size_(11, 8),
  square_size_mm_(40),
  R_gimbal2imubody_(Eigen::Matrix3d::Identity()),
  result_path_(resolve_result_path())
{
  try {
    const auto y = YAML::LoadFile(result_path_);
    if (y["pattern_cols"] && y["pattern_rows"])
      pattern_size_ = {y["pattern_cols"].as<int>(), y["pattern_rows"].as<int>()};
    if (y["square_size_mm"]) square_size_mm_ = y["square_size_mm"].as<double>();
    if (y["R_gimbal2imubody"] && y["R_gimbal2imubody"].IsSequence() &&
        y["R_gimbal2imubody"].size() == 9) {
      auto v = y["R_gimbal2imubody"].as<std::vector<double>>();
      R_gimbal2imubody_ = Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(v.data());
    }
  } catch (const std::exception &) {
    // 缺文件或字段时用上面的默认值
  }
}

Calibrator::Calibrator(
  int pattern_cols, int pattern_rows, double square_size_mm,
  const Eigen::Matrix3d & R_gimbal2imubody)
: pattern_size_(pattern_cols, pattern_rows),
  square_size_mm_(square_size_mm),
  R_gimbal2imubody_(R_gimbal2imubody),
  result_path_(resolve_result_path())
{
}

void Calibrator::invalidate_results()
{
  camera_ = has_preset_camera_ ? preset_camera_ : CameraResult{};
  handeye_ = {};
  calibrated_at_.clear();
}

void Calibrator::set_R_gimbal2imubody(const Eigen::Matrix3d & R)
{
  R_gimbal2imubody_ = R;
  handeye_ = {};
}

bool Calibrator::set_camera(
  const cv::Mat & camera_matrix, const cv::Mat & distort_coeffs, double reproj_error)
{
  if (camera_matrix.rows != 3 || camera_matrix.cols != 3) return false;
  if (distort_coeffs.total() < 4) return false;

  cv::Mat K, dist;
  camera_matrix.convertTo(K, CV_64F);
  distort_coeffs.convertTo(dist, CV_64F);
  if (!K.isContinuous()) K = K.clone();
  if (!dist.isContinuous()) dist = dist.clone();
  dist = dist.reshape(1, 1).clone();

  for (int i = 0; i < 9; i++) {
    if (!std::isfinite(K.at<double>(i / 3, i % 3))) return false;
  }
  if (K.at<double>(0, 0) <= 0.0 || K.at<double>(1, 1) <= 0.0) return false;
  for (int i = 0; i < dist.cols; i++) {
    if (!std::isfinite(dist.at<double>(0, i))) return false;
  }

  preset_camera_.camera_matrix = K;
  preset_camera_.distort_coeffs = dist;
  preset_camera_.reproj_error = reproj_error;
  has_preset_camera_ = true;
  camera_ = preset_camera_;
  handeye_ = {};
  return true;
}

bool Calibrator::load_config_yaml(const std::string & config_path, bool load_intrinsics)
{
  YAML::Node y;
  try {
    y = YAML::LoadFile(tools::project_path(config_path));
  } catch (const std::exception &) {
    return false;
  }

  if (y["R_gimbal2imubody"] && y["R_gimbal2imubody"].IsSequence() &&
      y["R_gimbal2imubody"].size() == 9) {
    auto v = y["R_gimbal2imubody"].as<std::vector<double>>();
    R_gimbal2imubody_ = Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(v.data());
  }
  if (y["pattern_cols"] && y["pattern_rows"]) {
    pattern_size_ = {y["pattern_cols"].as<int>(), y["pattern_rows"].as<int>()};
  }
  if (y["square_size_mm"]) {
    square_size_mm_ = y["square_size_mm"].as<double>();
  }

  if (load_intrinsics && y["camera_matrix"] && y["camera_matrix"].IsSequence() &&
      y["camera_matrix"].size() == 9 && y["distort_coeffs"] &&
      y["distort_coeffs"].IsSequence() && y["distort_coeffs"].size() >= 4) {
    auto k_vec = y["camera_matrix"].as<std::vector<double>>();
    auto d_vec = y["distort_coeffs"].as<std::vector<double>>();
    cv::Mat K(3, 3, CV_64F);
    for (int i = 0; i < 9; i++) K.at<double>(i / 3, i % 3) = k_vec[i];
    cv::Mat dist(1, static_cast<int>(d_vec.size()), CV_64F);
    for (size_t i = 0; i < d_vec.size(); i++) dist.at<double>(0, static_cast<int>(i)) = d_vec[i];
    set_camera(K, dist, 0.0);
  }
  handeye_ = {};
  return true;
}

bool Calibrator::detect(
  const cv::Mat & img, std::vector<cv::Point2f> & corners, SampleParams & params,
  bool refine, bool allow_full_fallback) const
{
  corners.clear();
  if (img.empty()) return false;

  cv::Mat gray;
  if (img.channels() == 3)
    cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
  else
    gray = img;

  // 工业相机全分辨率找棋盘格很慢：适度缩小粗检再还原坐标（入库精修仍在原图执行）
  constexpr int kDetectMaxW = 640;
  double scale = 1.0;
  cv::Mat detect_gray = gray;
  if (gray.cols > kDetectMaxW) {
    scale = static_cast<double>(kDetectMaxW) / gray.cols;
    cv::resize(gray, detect_gray, cv::Size(), scale, scale, cv::INTER_AREA);
  }

  // 先快检；仅在允许时回退关 FAST_CHECK 的全图搜索（避免无板帧每帧阻塞）
  const int flags_fast =
    cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE | cv::CALIB_CB_FAST_CHECK;
  const int flags_full = cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE;
  bool ok = cv::findChessboardCorners(detect_gray, pattern_size_, corners, flags_fast);
  if (!ok && allow_full_fallback) {
    ok = cv::findChessboardCorners(detect_gray, pattern_size_, corners, flags_full);
  }
  if (!ok) return false;

  if (scale != 1.0) {
    const float inv = static_cast<float>(1.0 / scale);
    for (auto & c : corners) {
      c.x *= inv;
      c.y *= inv;
    }
  }

  if (refine) refine_corners(gray, corners);

  params = compute_params(corners, img.size(), pattern_size_);
  return true;
}

void Calibrator::refine_corners(const cv::Mat & img, std::vector<cv::Point2f> & corners) const
{
  if (corners.empty() || img.empty()) return;
  cv::Mat gray;
  if (img.channels() == 3)
    cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
  else
    gray = img;
  cv::cornerSubPix(
    gray, corners, {5, 5}, {-1, -1},
    cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 20, 0.05));
}

SampleParams Calibrator::sample_params(
  const std::vector<cv::Point2f> & corners, cv::Size img_size) const
{
  return compute_params(corners, img_size, pattern_size_);
}

double Calibrator::quat_angle_rad(const Eigen::Quaterniond & a, const Eigen::Quaterniond & b)
{
  const Eigen::Quaterniond qa = a.normalized();
  const Eigen::Quaterniond qb = b.normalized();
  const double dot = std::clamp(std::abs(qa.dot(qb)), 0.0, 1.0);
  return 2.0 * std::acos(dot);
}

bool Calibrator::is_good_sample(const SampleParams & params) const
{
  if (samples_.empty()) return true;
  double best = 1e9;
  for (const auto & s : samples_) best = std::min(best, param_l1(params, s.params));
  return best > kMinParamDist;
}

bool Calibrator::is_good_sample(const SampleParams & params, const Eigen::Quaterniond * q) const
{
  if (samples_.empty()) return true;
  if (!q) return is_good_sample(params);

  double min_l1 = 1e9;
  double min_q_ang = 1e9;
  bool any_q = false;
  for (const auto & s : samples_) {
    min_l1 = std::min(min_l1, param_l1(params, s.params));
    if (s.has_q) {
      any_q = true;
      min_q_ang = std::min(min_q_ang, quat_angle_rad(*q, s.q));
    }
  }
  if (any_q && min_q_ang < kMinHandeyeAngleRad) return false;
  return (min_l1 > kMinParamDist) || (any_q && min_q_ang > kAcceptHandeyeAngleRad);
}

bool Calibrator::add_sample(
  const std::vector<cv::Point2f> & corners, const SampleParams & params, cv::Size img_size,
  const Eigen::Quaterniond * q)
{
  if (corners.size() != static_cast<size_t>(pattern_size_.width * pattern_size_.height))
    return false;
  if (!is_good_sample(params, q)) return false;

  img_size_ = img_size;
  Sample s;
  s.corners = corners;
  s.params = params;
  if (q) {
    s.q = q->normalized();
    s.has_q = true;
  }
  samples_.push_back(std::move(s));
  invalidate_results();
  return true;
}

void Calibrator::drop_last()
{
  if (samples_.empty()) return;
  samples_.pop_back();
  invalidate_results();
}

void Calibrator::reset()
{
  samples_.clear();
  invalidate_results();
}

std::vector<Calibrator::SampleView> Calibrator::sample_views() const
{
  std::vector<SampleView> out;
  out.reserve(samples_.size());
  for (const auto & s : samples_) out.push_back({s.corners, s.params, s.has_q});
  return out;
}

Progress Calibrator::progress() const
{
  Progress p;
  p.n = static_cast<int>(samples_.size());
  for (const auto & s : samples_)
    if (s.has_q) p.n_with_q++;
  if (samples_.empty()) return p;

  double min_x = 1e9, max_x = -1e9, min_y = 1e9, max_y = -1e9;
  double min_s = 1e9, max_s = -1e9, max_sk = 0;
  for (const auto & s : samples_) {
    min_x = std::min(min_x, s.params.x);
    max_x = std::max(max_x, s.params.x);
    min_y = std::min(min_y, s.params.y);
    max_y = std::max(max_y, s.params.y);
    min_s = std::min(min_s, s.params.size);
    max_s = std::max(max_s, s.params.size);
    max_sk = std::max(max_sk, s.params.skew);
  }
  p.x = std::min(1.0, (max_x - min_x) / kNeedX);
  p.y = std::min(1.0, (max_y - min_y) / kNeedY);
  p.size = std::min(1.0, (max_s - min_s) / kNeedSize);
  p.skew = std::min(1.0, max_sk / kNeedSkew);
  p.goodenough = p.x >= 1.0 && p.y >= 1.0 && p.size >= 1.0 && p.skew >= 1.0 && p.n >= kMinSamples;
  return p;
}

std::vector<cv::Point3f> Calibrator::object_points() const
{
  std::vector<cv::Point3f> pts;
  pts.reserve(pattern_size_.width * pattern_size_.height);
  for (int i = 0; i < pattern_size_.height; i++)
    for (int j = 0; j < pattern_size_.width; j++)
      pts.emplace_back(j * square_size_mm_, i * square_size_mm_, 0);
  return pts;
}

SampleParams Calibrator::compute_params(
  const std::vector<cv::Point2f> & corners, cv::Size img_size, cv::Size pattern_size)
{
  SampleParams p;
  cv::Point2f mean(0, 0);
  for (const auto & c : corners) mean += c;
  mean *= 1.f / static_cast<float>(corners.size());
  p.x = mean.x / img_size.width;
  p.y = mean.y / img_size.height;

  cv::Point2f ul, ur, dr, dl;
  outside_corners(corners, pattern_size, ul, ur, dr, dl);
  const double area = quad_area(ul, ur, dr, dl);
  p.size = std::sqrt(area / (img_size.width * img_size.height));
  p.skew = std::min(corner_angle_from_right(ul, ur, dr), corner_angle_from_right(ul, dl, dr));
  return p;
}

double Calibrator::param_l1(const SampleParams & a, const SampleParams & b)
{
  return std::abs(a.x - b.x) + std::abs(a.y - b.y) + std::abs(a.size - b.size) +
         std::abs(a.skew - b.skew);
}

bool Calibrator::calibrate_camera()
{
  if (static_cast<int>(samples_.size()) < kMinSamples) return false;

  const auto obj = object_points();
  std::vector<std::vector<cv::Point3f>> obj_points(samples_.size(), obj);
  std::vector<std::vector<cv::Point2f>> img_points;
  img_points.reserve(samples_.size());
  for (const auto & s : samples_) img_points.push_back(s.corners);

  cv::Mat camera_matrix, distort_coeffs;
  std::vector<cv::Mat> rvecs, tvecs;
  auto criteria = cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 40, 1e-6);
  cv::calibrateCamera(
    obj_points, img_points, img_size_, camera_matrix, distort_coeffs, rvecs, tvecs,
    cv::CALIB_FIX_K3 | cv::CALIB_USE_LU, criteria);

  double error_sum = 0;
  size_t total = 0;
  for (size_t i = 0; i < obj_points.size(); i++) {
    std::vector<cv::Point2f> proj;
    cv::projectPoints(obj_points[i], rvecs[i], tvecs[i], camera_matrix, distort_coeffs, proj);
    total += proj.size();
    for (size_t j = 0; j < proj.size(); j++) error_sum += cv::norm(img_points[i][j] - proj[j]);
  }

  camera_.camera_matrix = camera_matrix;
  camera_.distort_coeffs = distort_coeffs;
  camera_.reproj_error = error_sum / static_cast<double>(total);
  handeye_ = {};
  calibrated_at_ = now_local_string();
  return true;
}

bool Calibrator::calibrate_handeye()
{
  if (!has_camera()) return false;

  const auto obj = object_points();
  cv::Matx33d K(camera_.camera_matrix.ptr<double>());
  cv::Mat dist = camera_.distort_coeffs;

  std::vector<cv::Mat> R_gimbal2world_list, t_gimbal2world_list, rvecs, tvecs;
  std::vector<Eigen::Matrix3d> R_g2w_eigen_list;
  for (const auto & s : samples_) {
    if (!s.has_q) continue;
    Eigen::Matrix3d R_imubody2imuabs = s.q.normalized().toRotationMatrix();
    Eigen::Matrix3d R_gimbal2world =
      R_gimbal2imubody_.transpose() * R_imubody2imuabs * R_gimbal2imubody_;

    cv::Mat t_gimbal2world = cv::Mat::zeros(3, 1, CV_64F);
    cv::Mat R_gimbal2world_cv;
    cv::eigen2cv(R_gimbal2world, R_gimbal2world_cv);

    cv::Mat rvec, tvec;
    const bool pnp_ok =
      cv::solvePnP(obj, s.corners, K, dist, rvec, tvec, false, cv::SOLVEPNP_IPPE);
    if (!pnp_ok || tvec.rows != 3 || !std::isfinite(tvec.at<double>(2)) ||
        tvec.at<double>(2) <= 0.0) {
      continue;
    }

    R_gimbal2world_list.emplace_back(R_gimbal2world_cv);
    t_gimbal2world_list.emplace_back(t_gimbal2world);
    rvecs.emplace_back(rvec);
    tvecs.emplace_back(tvec);
    R_g2w_eigen_list.emplace_back(R_gimbal2world);
  }

  if (static_cast<int>(rvecs.size()) < kMinHandeye) return false;

  cv::Mat R_camera2gimbal, t_camera2gimbal;
  try {
    cv::calibrateHandEye(
      R_gimbal2world_list, t_gimbal2world_list, rvecs, tvecs, R_camera2gimbal, t_camera2gimbal);
  } catch (const cv::Exception &) {
    return false;
  }

  if (R_camera2gimbal.rows != 3 || R_camera2gimbal.cols != 3 || t_camera2gimbal.rows != 3) {
    return false;
  }
  R_camera2gimbal.convertTo(R_camera2gimbal, CV_64F);
  t_camera2gimbal.convertTo(t_camera2gimbal, CV_64F);
  for (int i = 0; i < 9; i++) {
    if (!std::isfinite(R_camera2gimbal.at<double>(i / 3, i % 3))) return false;
  }
  for (int i = 0; i < 3; i++) {
    if (!std::isfinite(t_camera2gimbal.at<double>(i, 0))) return false;
  }
  if (std::abs(cv::determinant(R_camera2gimbal) - 1.0) >= 0.05) return false;

  t_camera2gimbal /= 1e3;

  Eigen::Matrix3d R_camera2gimbal_eigen;
  cv::cv2eigen(R_camera2gimbal, R_camera2gimbal_eigen);
  const Eigen::Vector3d t_camera2gimbal_eigen(
    t_camera2gimbal.at<double>(0), t_camera2gimbal.at<double>(1), t_camera2gimbal.at<double>(2));
  Eigen::Matrix3d R_gimbal2ideal{{0, -1, 0}, {0, 0, -1}, {1, 0, 0}};
  Eigen::Matrix3d R_camera2ideal = R_gimbal2ideal * R_camera2gimbal_eigen;

  // 计算固定标定板在世界坐标系下的一致性指标（检验外参与 IMU 同步质量）
  const size_t n = rvecs.size();
  std::vector<Eigen::Matrix3d> R_b2w_list;
  std::vector<Eigen::Vector3d> t_b2w_list;
  R_b2w_list.reserve(n);
  t_b2w_list.reserve(n);
  Eigen::Vector3d t_sum = Eigen::Vector3d::Zero();
  Eigen::Matrix3d R_sum = Eigen::Matrix3d::Zero();
  for (size_t i = 0; i < n; i++) {
    cv::Mat R_b2c_cv;
    cv::Rodrigues(rvecs[i], R_b2c_cv);
    Eigen::Matrix3d R_b2c;
    cv::cv2eigen(R_b2c_cv, R_b2c);
    const Eigen::Vector3d t_b2c(
      tvecs[i].at<double>(0) / 1e3, tvecs[i].at<double>(1) / 1e3, tvecs[i].at<double>(2) / 1e3);
    const Eigen::Matrix3d R_b2w = R_g2w_eigen_list[i] * R_camera2gimbal_eigen * R_b2c;
    const Eigen::Vector3d t_b2w =
      R_g2w_eigen_list[i] * (R_camera2gimbal_eigen * t_b2c + t_camera2gimbal_eigen);
    R_b2w_list.push_back(R_b2w);
    t_b2w_list.push_back(t_b2w);
    t_sum += t_b2w;
    R_sum += R_b2w;
  }

  const Eigen::Vector3d t_mean = t_sum / static_cast<double>(n);
  Eigen::JacobiSVD<Eigen::Matrix3d> svd(R_sum, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Eigen::Matrix3d D = Eigen::Matrix3d::Identity();
  if ((svd.matrixU() * svd.matrixV().transpose()).determinant() < 0.0) D(2, 2) = -1.0;
  const Eigen::Matrix3d R_mean = svd.matrixU() * D * svd.matrixV().transpose();

  double pos_sq_sum = 0.0;
  double rot_sq_sum = 0.0;
  for (size_t i = 0; i < n; i++) {
    pos_sq_sum += (t_b2w_list[i] - t_mean).squaredNorm();
    const Eigen::Matrix3d dR = R_mean.transpose() * R_b2w_list[i];
    const double c = std::clamp((dR.trace() - 1.0) * 0.5, -1.0, 1.0);
    const double ang = std::acos(c);
    rot_sq_sum += ang * ang;
  }

  handeye_.R_camera2gimbal = R_camera2gimbal;
  handeye_.t_camera2gimbal = t_camera2gimbal;
  handeye_.ypr_deg = tools::eulers(R_camera2ideal, 1, 0, 2) * 57.3;
  handeye_.pos_consistency_mm = std::sqrt(pos_sq_sum / static_cast<double>(n)) * 1000.0;
  handeye_.rot_consistency_deg =
    std::sqrt(rot_sq_sum / static_cast<double>(n)) * 180.0 / CV_PI;
  handeye_.board_dist_m = std::hypot(t_mean.x(), t_mean.y());
  handeye_.board_ypr_deg = tools::eulers(R_mean, 2, 1, 0) * 57.3;
  handeye_.used_samples = static_cast<int>(n);
  calibrated_at_ = now_local_string();
  return true;
}

std::string Calibrator::yaml_snippet() const
{
  if (!has_camera()) return {};

  YAML::Emitter out;
  out << YAML::BeginMap;
  if (!calibrated_at_.empty()) {
    out << YAML::Key << "calibrated_at" << YAML::Value << calibrated_at_;
  }
  out << YAML::Comment(fmt::format("重投影误差: {:.4f}px", camera_.reproj_error));
  out << YAML::Key << "camera_matrix";
  out << YAML::Value << YAML::Flow
      << std::vector<double>(
           camera_.camera_matrix.begin<double>(), camera_.camera_matrix.end<double>());
  out << YAML::Key << "distort_coeffs";
  out << YAML::Value << YAML::Flow
      << std::vector<double>(
           camera_.distort_coeffs.begin<double>(), camera_.distort_coeffs.end<double>());
  if (has_handeye()) {
    out << YAML::Newline;
    out << YAML::Comment(fmt::format(
      "相机同理想情况的偏角: yaw{:.2f} pitch{:.2f} roll{:.2f} degree", handeye_.ypr_deg[0],
      handeye_.ypr_deg[1], handeye_.ypr_deg[2]));
    out << YAML::Newline;
    out << YAML::Comment(fmt::format(
      "手眼一致性: rot {:.3f} deg, pos {:.2f} mm ({} samples), 标定板距离: {:.2f} m",
      handeye_.rot_consistency_deg, handeye_.pos_consistency_mm, handeye_.used_samples,
      handeye_.board_dist_m));
    out << YAML::Key << "R_camera2gimbal";
    out << YAML::Value << YAML::Flow
        << std::vector<double>(
             handeye_.R_camera2gimbal.begin<double>(), handeye_.R_camera2gimbal.end<double>());
    out << YAML::Key << "t_camera2gimbal";
    out << YAML::Value << YAML::Flow
        << std::vector<double>(
             handeye_.t_camera2gimbal.begin<double>(), handeye_.t_camera2gimbal.end<double>());
  }
  out << YAML::Newline << YAML::EndMap;
  return out.c_str();
}

bool Calibrator::save_yaml() const { return write_yaml(result_path_); }

bool Calibrator::write_yaml(const std::string & path) const
{
  if (!has_camera()) return false;

  namespace fs = std::filesystem;
  try {
    fs::create_directories(fs::path(path).parent_path());
  } catch (const std::exception &) {
  }

  // 保留已有相机等非结果字段，避免冲掉
  YAML::Node keep;
  try {
    keep = YAML::LoadFile(path);
  } catch (const std::exception &) {
  }

  std::ostringstream out;
  out << "# 标定结果（SAVE 写回；棋盘格参数也在此修改）\n";
  out << "# 仅内参：./build/calibrate\n";
  out << "# 手眼标定：./build/calibrate --handeye --config=~/.config/ckyf_auto_aim/robot.yaml\n";
  out << "# 用法见 calibration.md\n\n";
  out << "pattern_cols: " << pattern_size_.width << "\n";
  out << "pattern_rows: " << pattern_size_.height << "\n";
  out << "square_size_mm: " << square_size_mm_ << "\n\n";

  const char * cam_keys[] = {"camera_name", "exposure_ms", "gain", "gamma", "vid_pid"};
  bool wrote_cam = false;
  for (const char * key : cam_keys) {
    if (!keep[key]) continue;
    if (!wrote_cam) {
      out << "# 相机（可选；缺省海康 exposure_ms=10 gain=16）\n";
      wrote_cam = true;
    }
    out << key << ": " << keep[key].Scalar() << "\n";
  }
  if (wrote_cam) out << "\n";

  if (keep["R_gimbal2imubody"] || !R_gimbal2imubody_.isApprox(Eigen::Matrix3d::Identity(), 1e-9)) {
    cv::Mat R_g2i_cv;
    cv::eigen2cv(R_gimbal2imubody_, R_g2i_cv);
    out << "R_gimbal2imubody: " << format_flow(R_g2i_cv) << "\n\n";
  }

  if (!calibrated_at_.empty()) out << "calibrated_at: \"" << calibrated_at_ << "\"\n";
  out << "# 重投影误差: " << fmt::format("{:.4f}px", camera_.reproj_error) << "\n";
  out << "camera_matrix: " << format_flow(camera_.camera_matrix) << "\n";
  out << "distort_coeffs: " << format_flow(camera_.distort_coeffs) << "\n";
  if (has_handeye()) {
    out << "# 相机同理想情况的偏角: yaw" << fmt::format("{:.2f}", handeye_.ypr_deg[0])
        << " pitch" << fmt::format("{:.2f}", handeye_.ypr_deg[1]) << " roll"
        << fmt::format("{:.2f}", handeye_.ypr_deg[2]) << " degree\n";
    out << "# 手眼一致性: rot " << fmt::format("{:.3f}", handeye_.rot_consistency_deg)
        << " deg, pos " << fmt::format("{:.2f}", handeye_.pos_consistency_mm) << " mm ("
        << handeye_.used_samples << " samples)\n";
    out << "# 标定板到世界坐标系原点的水平距离: " << fmt::format("{:.2f}", handeye_.board_dist_m)
        << " m\n";
    out << "# 标定板同竖直摆放时的偏角: yaw" << fmt::format("{:.2f}", handeye_.board_ypr_deg[0])
        << " pitch" << fmt::format("{:.2f}", handeye_.board_ypr_deg[1]) << " roll"
        << fmt::format("{:.2f}", handeye_.board_ypr_deg[2]) << " degree\n";
    out << "R_camera2gimbal: " << format_flow(handeye_.R_camera2gimbal) << "\n";
    out << "t_camera2gimbal: " << format_flow(handeye_.t_camera2gimbal) << "\n";
  }

  std::ofstream file(path);
  if (!file) return false;
  file << out.str();
  return static_cast<bool>(file);
}

}  // namespace sp_calibration
