#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <string>
#include <vector>

#include "apps/offline_debug/application.hpp"
#include "modules/rlog_source/rlog_source.h"

namespace
{

template <typename T>
void write_le(std::ofstream & os, T v)
{
  os.write(reinterpret_cast<const char *>(&v), static_cast<std::streamsize>(sizeof(T)));
}

void write_json_rec(std::ofstream & os, std::uint64_t ts_ns, const nlohmann::json & j)
{
  const std::string s = j.dump();
  write_le<std::uint8_t>(os, modules::RlogFileReader::kRecJson);
  write_le<std::uint64_t>(os, ts_ns);
  write_le<std::uint32_t>(os, static_cast<std::uint32_t>(s.size()));
  os.write(s.data(), static_cast<std::streamsize>(s.size()));
}

void write_img_rec(
  std::ofstream & os, std::uint64_t ts_ns, const std::string & stream_name,
  const std::vector<std::uint8_t> & jpeg)
{
  const nlohmann::json meta = {{"name", stream_name}, {"ts", ts_ns}};
  const std::string ms = meta.dump();
  write_le<std::uint8_t>(os, modules::RlogFileReader::kRecImg);
  write_le<std::uint64_t>(os, ts_ns);
  write_le<std::uint32_t>(os, static_cast<std::uint32_t>(ms.size()));
  os.write(ms.data(), static_cast<std::streamsize>(ms.size()));
  write_le<std::uint32_t>(os, static_cast<std::uint32_t>(jpeg.size()));
  os.write(reinterpret_cast<const char *>(jpeg.data()), static_cast<std::streamsize>(jpeg.size()));
}

std::vector<std::uint8_t> make_test_jpeg(int w, int h, cv::Scalar color)
{
  cv::Mat img(h, w, CV_8UC3, color);
  std::vector<std::uint8_t> buf;
  const bool ok = cv::imencode(".jpg", img, buf);
  assert(ok && !buf.empty());
  return buf;
}

void write_sample_rlog(const std::filesystem::path & path)
{
  std::ofstream os(path, std::ios::binary | std::ios::trunc);
  assert(os.is_open());

  write_le<std::uint32_t>(os, modules::RlogFileReader::kMagicV2);

  const auto jpg_raw = make_test_jpeg(160, 120, cv::Scalar(20, 120, 220));
  const auto jpg_reproj = make_test_jpeg(160, 120, cv::Scalar(220, 20, 20));

  const std::uint64_t t0 = 1000000000ULL;
  const std::uint64_t dt = 10000000ULL;

  // 刻意乱序写入：同一时刻 Image 写在 JSON 之前，以及 t0+dt 写在 t0 之前。
  write_img_rec(os, t0 + dt, "reprojection", jpg_reproj);
  write_img_rec(os, t0 + dt, "raw", jpg_raw);
  write_json_rec(
    os, t0 + dt,
    {{"gimbal_yaw", 0.2},
     {"gimbal_pitch", -0.05},
     {"gimbal_yaw_vel", 0.1},
     {"gimbal_pitch_vel", -0.02},
     {"bullet_speed", 22.0},
     {"bullet_count", 3},
     {"gimbal_mode", 1},
     {"acc_x", 1.5},
     {"acc_y", -0.5},
     {"acc_z", 9.8},
     {"right_down", true}});

  // 第一帧含完整四元数，与纯欧拉角路径均会被覆盖测试。
  write_img_rec(os, t0, "raw", jpg_raw);
  write_json_rec(
    os, t0,
    {{"gimbal_yaw", 0.1},
     {"gimbal_pitch", 0.05},
     {"gimbal_qw", 1.0},
     {"gimbal_qx", 0.0},
     {"gimbal_qy", 0.0},
     {"gimbal_qz", 0.0},
     {"bullet_speed", 23.0},
     {"acc_x", 0.2},
     {"acc_y", 0.3},
     {"acc_z", 9.81},
     {"right_down", false}});

  // 第三帧只有 reprojection 流，不应被自动选中的 raw 流混入。
  write_img_rec(os, t0 + 2 * dt, "reprojection", jpg_reproj);
}

void test_reader_sorting_and_stream_selection(const std::filesystem::path & path)
{
  modules::RlogFileReader reader;
  assert(reader.open(path.string()));
  assert(reader.version() == 2);
  assert(reader.entries().size() == 6);
  assert(reader.select_image_stream("") == "raw");
  assert(reader.select_image_stream("reprojection") == "reprojection");

  // 验证按 (ts_ns, kind) 排序：同 ts 下 Json(0) 排在 Image(1) 前面。
  for (std::size_t i = 1; i < reader.entries().size(); ++i) {
    const auto & a = reader.entries()[i - 1];
    const auto & b = reader.entries()[i];
    assert(a.ts_ns <= b.ts_ns);
    if (a.ts_ns == b.ts_ns) {
      assert(static_cast<std::uint8_t>(a.kind) <= static_cast<std::uint8_t>(b.kind));
    }
  }
  assert(reader.entries()[0].kind == modules::RlogRecordKind::Json);
  assert(reader.entries()[0].ts_ns == 1000000000ULL);
  assert(reader.entries()[1].kind == modules::RlogRecordKind::Image);
  assert(reader.entries()[1].stream_name == "raw");

  nlohmann::json obj;
  assert(reader.read_json(reader.entries()[0], obj));
  assert(std::abs(obj["gimbal_yaw"].get<double>() - 0.1) < 1e-6);

  cv::Mat img;
  assert(reader.read_image(reader.entries()[1], img));
  assert(img.cols == 160 && img.rows == 120);
  std::fprintf(stderr, "[PASS] test_reader_sorting_and_stream_selection\n");
}

void test_offline_debug_app_e2e(const std::filesystem::path & path)
{
  modules::RlogReplayOptions opts;
  opts.path = path.string();
  opts.speed = 0.0;  // 全速回放
  opts.loop = false;
  opts.auto_stop = true;
  opts.has_speed_override = true;
  opts.has_loop_override = true;

  offline_debug::Application app("configs/robot.template.yaml", opts);
  app.init();
  app.spin();

  const auto & src = app.template getComponent<modules::RlogSource>();
  const auto st = src.stats();
  assert(st.finished);
  assert(st.json_count == 2);
  assert(st.gimbal_count == 2);
  assert(st.chassis_count == 2);
  assert(st.referee_count == 2);
  assert(st.image_count == 2);  // 仅 "raw" 流两帧

  // 确认下游模块已通过 GSM 读到最新位姿、底盘加速度、裁判状态与图像帧。
  const auto & tracker = app.template getComponent<modules::ArmorTracker>().tracker;
  const auto * gs = tracker.samples.gimbal.latest();
  assert(gs != nullptr);
  assert(std::abs(gs->yaw - 0.2f) < 1e-5f);
  assert(std::abs(gs->pitch - (-0.05f)) < 1e-5f);
  assert(gs->bullet_count == 3);
  assert(gs->q.norm() > 0.99 && gs->q.norm() < 1.01);

  const auto * cs = tracker.samples.chassis.latest();
  assert(cs != nullptr);
  assert(std::abs(cs->acc_x - 1.5f) < 1e-5f);

  const auto * rs = tracker.samples.reference.latest();
  assert(rs != nullptr);
  assert(rs->right_down == true);

  const auto & dbg = app.template getComponent<modules::DebugVizModule>().render;
  const auto * img = dbg.image_bus_.latest();
  assert(img != nullptr);
  assert(img->id == 2);
  assert(!img->img.empty());

  std::fprintf(stderr, "[PASS] test_offline_debug_app_e2e\n");
}

}  // namespace

int main()
{
  const auto tmp = std::filesystem::temp_directory_path() / "test_rlog_source_sample.rlog";
  write_sample_rlog(tmp);
  test_reader_sorting_and_stream_selection(tmp);
  test_offline_debug_app_e2e(tmp);
  std::filesystem::remove(tmp);
  return 0;
}
