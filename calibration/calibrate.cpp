#include <fmt/core.h>
#include <yaml-cpp/yaml.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <omniscope/omniscope.hpp>
#include <opencv2/opencv.hpp>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "Driver/hikCamera/camera.hpp"
#include "calibration/calibrator.hpp"
#include "calibration/exiter.hpp"
#include "calibration/test_feed.hpp"
#include "modules/params/param_store.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

#ifdef AUTO_AIM_WITH_IO
#include "Driver/hikCamera/hikrobot/hikrobot.hpp"
#include "Driver/serial_bus/uart_port.hpp"
#endif

using namespace std::chrono_literals;

const std::string keys =
  "{help h usage ? |        | 输出命令行参数说明}"
  "{handeye e      |        | 开启手眼标定（接入云台四元数，标定板需保持静止）}"
  "{config c       |        | 机器人配置文件路径（默认 ~/.config/ckyf_auto_aim/robot.yaml）}"
  "{imu            | gimbal | 云台四元数来源: gimbal (串口 io::UartPort)}"
  "{recalib-cam    |        | 手眼模式下强制重标内参（默认复用 config 中已有内参）}"
  "{@config-path   |        | 可选位置参数：机器人配置文件路径（同 --config）}"
  "{test           |        | 无相机/无云台假数据源（联调测试用）}";

namespace
{
constexpr auto kAutoAddGap = std::chrono::milliseconds(250);
constexpr auto kUiGap = std::chrono::milliseconds(33);              // ~30fps 推流
constexpr auto kDetectGap = std::chrono::milliseconds(66);          // ~15Hz 常规棋盘格粗检
constexpr auto kFullFallbackGap = std::chrono::milliseconds(600);   // 慢速全搜兜底间隔
constexpr int kPreviewW = 480;

struct CamParams
{
  std::string camera_name = "hikCamera";
  double exposure_ms = 10.0;
  double gain = 16.0;
  double gamma = 1.0;
  std::string vid_pid = "2bdf:0001";
};

void overlay_cam_params(CamParams & p, const std::string & yaml_path)
{
  try {
    const auto y = YAML::LoadFile(yaml_path);
    if (y["camera_name"]) p.camera_name = y["camera_name"].as<std::string>();
    if (y["exposure_us"])
      p.exposure_ms = y["exposure_us"].as<double>() / 1e3;
    else if (y["exposure_ms"])
      p.exposure_ms = y["exposure_ms"].as<double>();
    if (y["gain"]) p.gain = y["gain"].as<double>();
    if (y["gamma"]) p.gamma = y["gamma"].as<double>();
    if (y["vid_pid"]) p.vid_pid = y["vid_pid"].as<std::string>();
  } catch (const std::exception &) {
  }
}

CamParams load_cam_params(const std::string & result_path, const std::string & config_path)
{
  CamParams p;
  overlay_cam_params(p, result_path);
  if (!config_path.empty()) overlay_cam_params(p, tools::project_path(config_path));
  return p;
}

double quat_angle_rad(const Eigen::Quaterniond & a, const Eigen::Quaterniond & b)
{
  const double dot = std::clamp(std::abs(a.normalized().dot(b.normalized())), 0.0, 1.0);
  return 2.0 * std::acos(dot);
}

std::unique_ptr<io::CameraBase> open_camera(const CamParams & p)
{
#ifdef AUTO_AIM_WITH_IO
  const double exposure_ms = p.exposure_ms;
  const bool is_hik = (p.camera_name == "hikrobot" || p.camera_name == "hikCamera");
  omniscope::log(
    "INFO", "open camera '{}' exposure={:.3f}ms ({:.0f}us) gain={:.1f} auto_gain={}",
    p.camera_name, exposure_ms, exposure_ms * 1e3, p.gain, is_hik);

  if (is_hik)
    return std::make_unique<io::HikRobot>(exposure_ms, p.gain, p.vid_pid, /*auto_gain=*/true);
  throw std::runtime_error("unknown camera_name: " + p.camera_name);
#else
  (void)p;
  throw std::runtime_error(
    "built with AUTO_AIM_WITH_IO=OFF; rebuild with hardware IO or pass --test");
#endif
}

#ifdef AUTO_AIM_WITH_IO
class UartImuReader
{
public:
  explicit UartImuReader(const std::string & config_path)
  {
    auto yaml = tools::load(config_path);
    const auto com_port = tools::read<std::string>(yaml, "com_port");
    const int baud_rate = yaml["baud_rate"] ? yaml["baud_rate"].as<int>() : 115200;
    if (yaml["exposure_ms"]) {
      exposure_ms_ = yaml["exposure_ms"].as<double>();
    }
    if (yaml["imu_fixed_offset_ms"]) {
      imu_fixed_offset_ms_ = yaml["imu_fixed_offset_ms"].as<double>();
      imu_auto_half_exposure_ =
        yaml["imu_auto_half_exposure"] ? yaml["imu_auto_half_exposure"].as<bool>() : true;
      imu_time_offset_ms_ =
        imu_fixed_offset_ms_ + (imu_auto_half_exposure_ ? 0.5 * exposure_ms_ : 0.0);
    } else if (yaml["imu_time_offset_ms"]) {
      imu_time_offset_ms_ = yaml["imu_time_offset_ms"].as<double>();
      imu_fixed_offset_ms_ = imu_time_offset_ms_;
      imu_auto_half_exposure_ = false;
    }

    port_.registerCallback(io::GimbalMsg, [this](const io::GimbalToVision & msg) {
      const auto st = io::UartPort::make_state(msg);
      const auto t = std::chrono::steady_clock::now();
      {
        std::lock_guard<std::mutex> lock(imu_mtx_);
        imu_buf_.push_back({st.q.normalized(), t});
        while (
          imu_buf_.size() > kMaxImuBufSize ||
          (imu_buf_.size() > 2 && tools::delta_time(t, imu_buf_.front().t) > kMaxImuHistorySec)) {
          imu_buf_.pop_front();
        }
      }
      imu_cv_.notify_all();
    });

    port_.open_and_spin(com_port, baud_rate);

    {
      std::unique_lock<std::mutex> lock(imu_mtx_);
      imu_cv_.wait(lock, [this] { return !imu_buf_.empty() || quit_.load(); });
    }
    omniscope::log(
      "INFO",
      "[UartImuReader] First q received ({} @ {}). imu_time_offset_ms={:.2f} (fixed={:.2f}, "
      "exposure_ms={:.2f}, auto_half_exp={})",
      com_port, baud_rate, imu_time_offset_ms_, imu_fixed_offset_ms_, exposure_ms_,
      imu_auto_half_exposure_ ? 1 : 0);
  }

  ~UartImuReader()
  {
    quit_ = true;
    imu_cv_.notify_all();
    port_.close();
  }

  Eigen::Quaterniond q(std::chrono::steady_clock::time_point t)
  {
    const auto offset = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double, std::milli>(imu_time_offset_ms_));
    const auto t_query = t - offset;

    std::unique_lock<std::mutex> lock(imu_mtx_);
    if (imu_buf_.empty()) {
      imu_cv_.wait_for(
        lock, std::chrono::milliseconds(20), [this] { return !imu_buf_.empty() || quit_.load(); });
    }
    if (imu_buf_.empty()) {
      return Eigen::Quaterniond::Identity();
    }

    if (t_query > imu_buf_.back().t) {
      imu_cv_.wait_for(lock, std::chrono::milliseconds(3), [this, t_query] {
        return quit_.load() || (!imu_buf_.empty() && imu_buf_.back().t >= t_query);
      });
    }
    if (imu_buf_.empty()) {
      return Eigen::Quaterniond::Identity();
    }

    if (t_query <= imu_buf_.front().t) {
      return imu_buf_.front().q.normalized();
    }
    if (t_query >= imu_buf_.back().t) {
      if (imu_buf_.size() >= 2) {
        const auto & a = imu_buf_[imu_buf_.size() - 2];
        const auto & b = imu_buf_.back();
        const double dt_ab = tools::delta_time(b.t, a.t);
        const double dt_ex = std::min(tools::delta_time(t_query, b.t), kMaxExtrapSec);
        if (dt_ab > 1e-5 && dt_ab < 0.05 && dt_ex > 1e-6) {
          Eigen::Quaterniond dq = a.q.conjugate() * b.q;
          if (dq.w() < 0.0) dq.coeffs() = -dq.coeffs();
          const Eigen::AngleAxisd aa(dq);
          const double ext_ang = std::min(aa.angle() * (dt_ex / dt_ab), 0.15);
          return (b.q * Eigen::Quaterniond(Eigen::AngleAxisd(ext_ang, aa.axis()))).normalized();
        }
      }
      return imu_buf_.back().q.normalized();
    }

    auto it = std::upper_bound(
      imu_buf_.begin(), imu_buf_.end(), t_query,
      [](std::chrono::steady_clock::time_point tp, const TimedQuat & elem) {
        return tp < elem.t;
      });
    if (it == imu_buf_.begin()) return it->q.normalized();
    if (it == imu_buf_.end()) return imu_buf_.back().q.normalized();
    const auto & a = *(it - 1);
    const auto & b = *it;
    const double t_ab = tools::delta_time(b.t, a.t);
    const double t_ac = tools::delta_time(t_query, a.t);
    const double k = (t_ab > 1e-9) ? std::clamp(t_ac / t_ab, 0.0, 1.0) : 0.0;
    return a.q.slerp(k, b.q).normalized();
  }

private:
  struct TimedQuat
  {
    Eigen::Quaterniond q;
    std::chrono::steady_clock::time_point t;
  };

  io::UartPort port_;
  std::atomic<bool> quit_{false};
  double imu_time_offset_ms_ = 0.0;
  double imu_fixed_offset_ms_ = 0.0;
  double exposure_ms_ = 0.0;
  bool imu_auto_half_exposure_ = false;

  std::mutex imu_mtx_;
  std::condition_variable imu_cv_;
  std::deque<TimedQuat> imu_buf_;
  static constexpr size_t kMaxImuBufSize = 512;
  static constexpr double kMaxImuHistorySec = 0.35;
  static constexpr double kMaxExtrapSec = 0.008;
};
#endif

void init_remote_logger(bool test_feed)
{
  omniscope::RemoteLogger::Config cfg;
  cfg.sender_name = test_feed ? "calibrate-test" : "calibrate";
  cfg.app = "calibrate";
  cfg.heartbeat_interval_ms = 500;
  cfg.enable_remote = true;
  cfg.enable_local = true;
  cfg.img_width = 0;  // 预览已缩到 480，JPEG 不再二次缩放
  cfg.img_quality = 28;
  omniscope::init(cfg);
}

cv::Mat annotate_preview(
  const cv::Mat & img, const std::vector<cv::Point2f> & live_corners, bool found,
  const sp_calibration::Calibrator & calib, bool undistort, bool flash, int preview_w,
  bool handeye_mode, const Eigen::Vector3d & gimbal_ypr_deg, bool gimbal_still, int n_with_q)
{
  cv::Mat small;
  const double scale =
    (preview_w > 0 && img.cols > preview_w) ? static_cast<double>(preview_w) / img.cols : 1.0;
  if (scale != 1.0)
    cv::resize(img, small, cv::Size(), scale, scale, cv::INTER_AREA);
  else
    small = img.clone();

  const auto pattern = calib.pattern_size();
  for (const auto & s : calib.sample_views()) {
    cv::circle(
      small, {static_cast<int>(s.params.x * small.cols), static_cast<int>(s.params.y * small.rows)},
      3, s.has_q ? cv::Scalar(80, 220, 120) : cv::Scalar(40, 160, 220), -1, cv::LINE_AA);
  }

  if (found && !live_corners.empty()) {
    std::vector<cv::Point2f> scaled = live_corners;
    if (scale != 1.0) {
      for (auto & c : scaled) {
        c.x = static_cast<float>(c.x * scale);
        c.y = static_cast<float>(c.y * scale);
      }
    }
    cv::drawChessboardCorners(small, pattern, scaled, true);
  }

  if (undistort && calib.has_camera()) {
    cv::Mat K = calib.camera().camera_matrix.clone();
    K.at<double>(0, 0) *= scale;
    K.at<double>(1, 1) *= scale;
    K.at<double>(0, 2) *= scale;
    K.at<double>(1, 2) *= scale;
    cv::Mat und;
    cv::undistort(small, und, K, calib.camera().distort_coeffs);
    small = und;
  }

  if (handeye_mode) {
    const std::string hud = fmt::format(
      "Y:{:+.1f} P:{:+.1f} R:{:+.1f}  {}  q={}", gimbal_ypr_deg[0], gimbal_ypr_deg[1],
      gimbal_ypr_deg[2], gimbal_still ? "STILL" : "MOVING", n_with_q);
    cv::putText(small, hud, {8, 22}, cv::FONT_HERSHEY_SIMPLEX, 0.5, {0, 0, 0}, 3, cv::LINE_AA);
    cv::putText(
      small, hud, {8, 22}, cv::FONT_HERSHEY_SIMPLEX, 0.5,
      gimbal_still ? cv::Scalar(80, 240, 120) : cv::Scalar(60, 180, 255), 1, cv::LINE_AA);
  }

  if (flash) cv::rectangle(small, cv::Rect(0, 0, small.cols, small.rows), {0, 220, 0}, 4);
  return small;
}

nlohmann::json status_json(
  const sp_calibration::Progress & prog, const sp_calibration::Calibrator & calib, bool board,
  bool undistort, const std::string & hint, double exposure_us, bool handeye_mode,
  int effective_min_n, bool gimbal_still)
{
  nlohmann::json j;
  j["calib"] = true;
  j["board"] = board ? 1 : 0;
  j["n"] = prog.n;
  j["min_n"] = effective_min_n;
  j["handeye"] = handeye_mode ? 1 : 0;
  j["n_with_q"] = prog.n_with_q;
  j["min_handeye"] = sp_calibration::Calibrator::kMinHandeye;
  j["has_handeye"] = calib.has_handeye() ? 1 : 0;
  j["gimbal_still"] = gimbal_still ? 1 : 0;
  j["x"] = prog.x;
  j["y"] = prog.y;
  j["size"] = prog.size;
  j["skew"] = prog.skew;
  j["goodenough"] = prog.goodenough ? 1 : 0;
  j["hint"] = hint;
  j["undistort"] = undistort ? 1 : 0;
  j["has_cam"] = calib.has_camera() ? 1 : 0;
  j["reproj"] = calib.has_camera() ? calib.camera().reproj_error : -1.0;
  j["exposure_us"] = exposure_us;
  if (!calib.calibrated_at().empty()) j["calibrated_at"] = calib.calibrated_at();
  nlohmann::json samples = nlohmann::json::array();
  for (const auto & s : calib.sample_views()) {
    samples.push_back(
      {{"x", s.params.x}, {"y", s.params.y}, {"size", s.params.size}, {"skew", s.params.skew}});
  }
  j["samples"] = samples;
  return j;
}

nlohmann::json result_json(
  const sp_calibration::Calibrator & calib, bool saved, const std::string & hint,
  int effective_min_n)
{
  nlohmann::json j;
  j["calib"] = true;
  j["calib_done"] = 1;
  j["saved"] = saved ? 1 : 0;
  j["hint"] = hint;
  j["has_cam"] = calib.has_camera() ? 1 : 0;
  j["n"] = calib.size();
  j["min_n"] = effective_min_n;
  j["n_with_q"] = calib.progress().n_with_q;
  j["reproj"] = calib.camera().reproj_error;
  j["calibrated_at"] = calib.calibrated_at();
  j["result_path"] = calib.result_path();
  j["camera_matrix"] = std::vector<double>(
    calib.camera().camera_matrix.begin<double>(), calib.camera().camera_matrix.end<double>());
  j["distort_coeffs"] = std::vector<double>(
    calib.camera().distort_coeffs.begin<double>(), calib.camera().distort_coeffs.end<double>());
  j["has_handeye"] = calib.has_handeye() ? 1 : 0;
  if (calib.has_handeye()) {
    const auto & he = calib.handeye();
    j["R_camera2gimbal"] = std::vector<double>(
      he.R_camera2gimbal.begin<double>(), he.R_camera2gimbal.end<double>());
    j["t_camera2gimbal"] = std::vector<double>(
      he.t_camera2gimbal.begin<double>(), he.t_camera2gimbal.end<double>());
    j["handeye_ypr_deg"] = {he.ypr_deg[0], he.ypr_deg[1], he.ypr_deg[2]};
    j["handeye_rot_consistency_deg"] = he.rot_consistency_deg;
    j["handeye_pos_consistency_mm"] = he.pos_consistency_mm;
  }
  return j;
}

}  // namespace

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }

  const bool handeye_mode = cli.has("handeye");
  const bool recalib_cam = cli.has("recalib-cam");
  std::string config_path = cli.get<std::string>("config");
  if (config_path.empty()) config_path = cli.get<std::string>("@config-path");
  const bool test_feed = cli.has("test");
  const std::string imu_source = cli.get<std::string>("imu");
  if (config_path.empty()) {
    config_path =
      test_feed ? tools::default_template_path() : tools::default_robot_config_path();
  } else {
    config_path = tools::expand_home(config_path);
  }

  init_remote_logger(test_feed);
  tools::Exiter exiter;

  if (imu_source != "gimbal") {
    omniscope::log("ERROR", "invalid --imu '{}', expected 'gimbal'", imu_source);
    omniscope::shutdown();
    return 1;
  }

  sp_calibration::Calibrator calib;
  if (!config_path.empty()) {
    const bool loaded = calib.load_config_yaml(config_path, handeye_mode && !recalib_cam);
    if (!loaded) {
      omniscope::log("ERROR", "failed to load config yaml: {}", tools::project_path(config_path));
      omniscope::shutdown();
      return 1;
    }
  }
  const bool use_preset_cam = handeye_mode && !recalib_cam && calib.has_preset_camera();
  const int effective_min_n =
    use_preset_cam ? sp_calibration::Calibrator::kMinHandeye
                   : sp_calibration::Calibrator::kMinSamples;
  if (handeye_mode && !recalib_cam && !calib.has_preset_camera()) {
    omniscope::log(
      "WARN",
      "no valid preset intrinsics in '{}'; will calibrate intrinsics + handeye (need >= {} samples)",
      config_path, sp_calibration::Calibrator::kMinSamples);
  }

  CamParams cam_params = load_cam_params(calib.result_path(), config_path);
  std::unique_ptr<io::CameraBase> camera;
  try {
    camera = test_feed ? calib_test_feed::make(calib.pattern_size()) : open_camera(cam_params);
  } catch (const std::exception & e) {
    omniscope::log("ERROR", "failed to open camera: {}", e.what());
    omniscope::shutdown();
    return 1;
  }

#ifdef AUTO_AIM_WITH_IO
  std::unique_ptr<UartImuReader> gimbal;
#endif
  std::function<Eigen::Quaterniond(std::chrono::steady_clock::time_point)> read_imu;
  const auto imu_t0 = std::chrono::steady_clock::now();

  if (handeye_mode) {
    if (test_feed) {
      omniscope::log(
        "WARN", "CALIB_TEST_FEED active (--test); using synthetic step-and-hold IMU quaternions");
      read_imu = [imu_t0](std::chrono::steady_clock::time_point tp) {
        const double t = std::chrono::duration<double>(tp - imu_t0).count();
        const int step = static_cast<int>(std::floor(t / 1.2));
        const double yaw = 0.25 * std::sin(step * 1.3);
        const double pitch = 0.15 * std::cos(step * 0.9);
        Eigen::AngleAxisd yaw_aa(yaw, Eigen::Vector3d::UnitZ());
        Eigen::AngleAxisd pitch_aa(pitch, Eigen::Vector3d::UnitY());
        return (yaw_aa * pitch_aa).normalized();
      };
    } else {
#ifdef AUTO_AIM_WITH_IO
      gimbal = std::make_unique<UartImuReader>(config_path);
      read_imu = [&](std::chrono::steady_clock::time_point tp) { return gimbal->q(tp); };
#else
      omniscope::log(
        "ERROR",
        "--handeye requires AUTO_AIM_WITH_IO=ON for serial IMU; rebuild with IO or pass --test");
      omniscope::shutdown();
      return 1;
#endif
    }
  }

  std::string hint = test_feed
                       ? "TEST FEED on — no real camera"
                       : (handeye_mode ? "keep board FIXED, rotate gimbal & pause at each pose"
                                       : "open host calibrate page, wave the board");
  bool undistort = false;
  bool want_add = false;
  bool quit_cmd = false;
  bool finished = false;
  bool has_prev_q = false;
  bool gimbal_still = !handeye_mode;
  bool gimbal_slow = !handeye_mode;
  Eigen::Quaterniond prev_q = Eigen::Quaterniond::Identity();
  std::chrono::steady_clock::time_point prev_stamp{};
  Eigen::Vector3d live_ypr_deg = Eigen::Vector3d::Zero();
  auto last_add = std::chrono::steady_clock::now() - kAutoAddGap;
  auto flash_until = std::chrono::steady_clock::now();
  auto last_ui = std::chrono::steady_clock::now() - kUiGap;

  if (test_feed) {
    omniscope::log("WARN", "CALIB_TEST_FEED active (--test); sender=calibrate-test");
  }
  if (handeye_mode) {
    omniscope::log(
      "INFO",
      "handeye calibrate (imu={}, config='{}', preset_cam={}, min_n={}), board {}x{}, save -> {}",
      test_feed ? "synthetic" : imu_source, config_path, use_preset_cam ? 1 : 0, effective_min_n,
      calib.pattern_size().width, calib.pattern_size().height, calib.result_path());
  } else {
    omniscope::log(
      "INFO", "intrinsics-only calibrate, board {}x{}, save -> {}", calib.pattern_size().width,
      calib.pattern_size().height, calib.result_path());
  }
  omniscope::log("INFO", "run: ./library/OmniScope/host/start.sh  then Calibrate in the portal");

  auto do_calibrate = [&](const std::string & host_time) {
    if (finished) return;
    const auto prog = calib.progress();
    if (prog.n < effective_min_n) {
      hint = fmt::format("need >= {} samples", effective_min_n);
      return;
    }
    if (handeye_mode && prog.n_with_q < sp_calibration::Calibrator::kMinHandeye) {
      hint = fmt::format(
        "need >= {} samples with gimbal quaternion", sp_calibration::Calibrator::kMinHandeye);
      return;
    }
    hint = "calibrating...";
    omniscope::plot(status_json(
      prog, calib, false, false, hint, cam_params.exposure_ms * 1e3, handeye_mode, effective_min_n,
      gimbal_still));
    if (!use_preset_cam) {
      if (!calib.calibrate_camera()) {
        hint = "camera calib failed";
        omniscope::log("ERROR", "{}", hint);
        omniscope::plot(status_json(
          prog, calib, false, false, hint, cam_params.exposure_ms * 1e3, handeye_mode,
          effective_min_n, gimbal_still));
        return;
      }
    }
    if (handeye_mode) {
      if (!calib.calibrate_handeye()) {
        hint = "handeye calib failed (need diverse yaw+pitch poses, board fixed)";
        omniscope::log("ERROR", "{}", hint);
        omniscope::plot(status_json(
          prog, calib, false, false, hint, cam_params.exposure_ms * 1e3, handeye_mode,
          effective_min_n, gimbal_still));
        return;
      }
    }
    if (!host_time.empty()) calib.set_calibrated_at(host_time);

    const bool saved = calib.save_yaml();
    bool wrote_robot_cfg = false;
    if (!test_feed && !config_path.empty() && calib.has_camera()) {
      auto format_flow = [](const cv::Mat & m) {
        std::string s = "[";
        const int total = m.rows * m.cols;
        const double * ptr = m.ptr<double>();
        for (int i = 0; i < total; ++i) {
          if (i > 0) s += ", ";
          s += fmt::format("{:.16g}", ptr[i]);
        }
        s += "]";
        return s;
      };
      std::vector<std::pair<std::string, std::string>> updates = {
        {"camera_matrix", format_flow(calib.camera().camera_matrix)},
        {"distort_coeffs", format_flow(calib.camera().distort_coeffs)},
      };
      if (handeye_mode && calib.has_handeye()) {
        updates.emplace_back("R_camera2gimbal", format_flow(calib.handeye().R_camera2gimbal));
        updates.emplace_back("t_camera2gimbal", format_flow(calib.handeye().t_camera2gimbal));
      }
      const auto patch_res = modules::param_store::patch_keys_safely(
        tools::project_path(config_path), tools::default_template_path(), updates,
        tools::default_robot_backup_dir(), 20);
      wrote_robot_cfg = patch_res.ok;
      if (!patch_res.ok) {
        omniscope::log(
          "ERROR", "direct writeback to '{}' failed: {}", config_path, patch_res.error);
      } else {
        omniscope::log("INFO", "direct writeback to '{}' succeeded", config_path);
      }
    }
    if (wrote_robot_cfg) {
      hint = fmt::format("saved to {} ({})", config_path, calib.calibrated_at());
      omniscope::log("INFO", "{}", hint);
    } else if (saved) {
      hint = fmt::format("saved {} ({})", calib.result_path(), calib.calibrated_at());
      omniscope::log("INFO", "{}", hint);
    } else {
      hint = fmt::format(
        "calib ok ({:.4f}px) but save failed: {}", calib.camera().reproj_error,
        calib.result_path());
      omniscope::log("ERROR", "{}", hint);
    }
    fmt::print("\n{}\n", calib.yaml_snippet());

    finished = true;
    auto payload = result_json(calib, saved, hint, effective_min_n);
    omniscope::plot(payload);
    for (int i = 0; i < 5; i++) {
      omniscope::plot(payload);
      std::this_thread::sleep_for(20ms);
    }
  };

  auto apply_remote = [&](const nlohmann::json & msg) {
    const auto cmd = msg.value("cmd", "");
    if (cmd.empty()) return;
    if (cmd == "add")
      want_add = true;
    else if (cmd == "calibrate")
      do_calibrate(msg.value("host_time", ""));
    else if (cmd == "drop") {
      if (!finished) {
        calib.drop_last();
        hint = "dropped last sample";
      }
    } else if (cmd == "reset") {
      if (!finished) {
        calib.reset();
        undistort = false;
        hint = "reset";
      }
    } else if (cmd == "set_exposure") {
      if (finished || test_feed) return;
      double us = cam_params.exposure_ms * 1e3;
      if (msg.contains("exposure_us"))
        us = msg.value("exposure_us", us);
      else if (msg.contains("exposure_ms"))
        us = msg.value("exposure_ms", us) * 1e3;
      if (us < 1.0) us = 1.0;
      if (us > 1e6) us = 1e6;
      camera.reset();
      cam_params.exposure_ms = us / 1e3;
      try {
        camera = open_camera(cam_params);
        hint = fmt::format("exposure {:.3f} ms (reopened)", cam_params.exposure_ms);
        omniscope::log("INFO", "{}", hint);
      } catch (const std::exception & e) {
        hint = fmt::format("reopen failed: {}", e.what());
        omniscope::log("ERROR", "{}", hint);
      }
    } else if (cmd == "quit" || cmd == "done") {
      quit_cmd = true;
      hint = "host done, exiting";
      omniscope::log("INFO", "quit by host");
    }
  };

  auto apply_cmd = [&](const std::string & cmd) { apply_remote({{"cmd", cmd}}); };

  cv::Mat img;
  std::chrono::steady_clock::time_point stamp;
  auto last_detect = std::chrono::steady_clock::now() - kDetectGap;
  auto last_full_fallback = std::chrono::steady_clock::now() - kFullFallbackGap;
  std::vector<cv::Point2f> last_corners;
  bool last_found = false;

  while (!exiter.exit() && !quit_cmd) {
    nlohmann::json remote;
    while (omniscope::poll_json(remote)) apply_remote(remote);
    std::string legacy;
    while (omniscope::RemoteLogger::instance().poll_calib_cmd(legacy)) apply_cmd(legacy);

    if (finished) {
      std::this_thread::sleep_for(20ms);
      continue;
    }

    if (!camera) {
      std::this_thread::sleep_for(50ms);
      continue;
    }

    camera->read(img, stamp);
    if (img.empty()) break;

    Eigen::Quaterniond q_now = Eigen::Quaterniond::Identity();
    if (handeye_mode) {
      q_now = read_imu(stamp).normalized();
      const Eigen::Matrix3d R_g2w =
        calib.R_gimbal2imubody().transpose() * q_now.toRotationMatrix() * calib.R_gimbal2imubody();
      live_ypr_deg = tools::eulers(R_g2w, 2, 1, 0) * 57.3;
      if (has_prev_q) {
        const double dt = std::chrono::duration<double>(stamp - prev_stamp).count();
        if (dt > 1e-4 && dt < 0.5) {
          const double omega = quat_angle_rad(prev_q, q_now) / dt;
          gimbal_still = omega < 0.08;
          gimbal_slow = omega < 0.25;
        } else {
          gimbal_still = false;
          gimbal_slow = false;
        }
      } else {
        gimbal_still = false;
        gimbal_slow = false;
      }
      prev_q = q_now;
      prev_stamp = stamp;
      has_prev_q = true;
    }

    const auto now = std::chrono::steady_clock::now();
    const bool do_detect = want_add || (now - last_detect >= kDetectGap);
    if (do_detect) {
      last_detect = now;
      const bool allow_full = want_add || (now - last_full_fallback >= kFullFallbackGap);
      if (allow_full) last_full_fallback = now;

      std::vector<cv::Point2f> corners;
      sp_calibration::SampleParams params;
      const bool found = calib.detect(img, corners, params, /*refine=*/false, allow_full);
      last_corners = corners;
      last_found = found;

      const bool cooled = now - last_add >= kAutoAddGap;
      if (found && cooled) {
        if (!handeye_mode) {
          if (want_add || calib.is_good_sample(params)) {
            auto refined = corners;
            calib.refine_corners(img, refined);
            const auto refined_params = calib.sample_params(refined, img.size());
            if (calib.add_sample(refined, refined_params, img.size(), nullptr)) {
              last_add = now;
              flash_until = now + std::chrono::milliseconds(180);
              hint = fmt::format("added #{}", calib.size());
              omniscope::log("INFO", "sample {} added", calib.size());
            } else if (want_add) {
              hint = "sample too similar, move the board";
            }
          }
        } else {
          const bool can_auto = gimbal_still && calib.is_good_sample(params, &q_now);
          const bool can_manual = want_add && gimbal_slow;
          if (want_add && !gimbal_slow) {
            hint = "gimbal moving too fast — hold still before ADD";
          } else if (can_manual || can_auto) {
            auto refined = corners;
            calib.refine_corners(img, refined);
            const auto refined_params = calib.sample_params(refined, img.size());
            if (calib.add_sample(refined, refined_params, img.size(), &q_now)) {
              last_add = now;
              flash_until = now + std::chrono::milliseconds(180);
              const auto prog = calib.progress();
              hint = fmt::format(
                "added #{} (q={}, Y:{:+.1f} P:{:+.1f})", calib.size(), prog.n_with_q,
                live_ypr_deg[0], live_ypr_deg[1]);
              omniscope::log(
                "INFO", "sample {} added (q={}, Y={:+.2f} P={:+.2f} R={:+.2f} deg)", calib.size(),
                prog.n_with_q, live_ypr_deg[0], live_ypr_deg[1], live_ypr_deg[2]);
            } else if (want_add) {
              hint = "pose too similar — rotate gimbal to a new yaw/pitch";
            }
          }
        }
      }
      want_add = false;
    }

    if (now - last_ui >= kUiGap) {
      last_ui = now;
      const auto prog = calib.progress();
      const bool flash = now < flash_until;
      cv::Mat view = annotate_preview(
        img, last_corners, last_found, calib, undistort, flash, kPreviewW, handeye_mode,
        live_ypr_deg, gimbal_still, prog.n_with_q);
      omniscope::plot(status_json(
        prog, calib, last_found, undistort, hint, cam_params.exposure_ms * 1e3, handeye_mode,
        effective_min_n, gimbal_still));
      omniscope::plot_image(view, {{"name", "calibrate"}});
    }
  }

  omniscope::shutdown();
  return 0;
}
