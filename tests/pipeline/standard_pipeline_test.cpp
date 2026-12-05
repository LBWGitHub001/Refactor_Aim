#include <cmath>
#include <cstdio>

#include "apps/standard/application.hpp"

namespace
{

int failures = 0;

void expect(bool cond, const char * msg)
{
  if (!cond) {
    std::fprintf(stderr, "FAIL: %s\n", msg);
    ++failures;
  }
}

void expect_eq(int got, int want, const char * msg)
{
  if (got != want) {
    std::fprintf(stderr, "FAIL: %s (got %d want %d)\n", msg, got, want);
    ++failures;
  }
}

void expect_near(double got, double want, const char * msg)
{
  if (std::fabs(got - want) > 1e-9) {
    std::fprintf(stderr, "FAIL: %s (got %.9f want %.9f)\n", msg, got, want);
    ++failures;
  }
}

}  // namespace

int main()
{
  {
    standard_app::Application app;
    app.init();
    app.camera.pump = true;
    for (int i = 0; i < 5; ++i) {
      app.spin_once();
    }

    expect_eq(app.detector.runs.load(), 5, "detector runs");
    expect_eq(app.tracker.runs.load(), 5, "tracker runs");
    expect_eq(app.aim.runs.load(), 5, "aim runs");
    expect_eq(app.uart.sent.load(), 5, "uart sent");

    const auto log = app.uart.sent_log();
    expect_eq(static_cast<int>(log.size()), 5, "sent_log size");
    for (int i = 0; i < 5 && i < static_cast<int>(log.size()); ++i) {
      expect_eq(log[i].frame_id, i, "frame_id");
      expect(log[i].cmd.control, "control");
      expect(log[i].cmd.shoot, "shoot");
      expect_near(log[i].cmd.yaw, 0.3, "yaw");
      expect_near(log[i].cmd.pitch, 0.13, "pitch");
      expect_eq(static_cast<int>(log[i].seq), i + 1, "seq");
    }
  }

  {
    standard_app::Application app;
    app.init();
    app.camera.pump = true;
    app.camera.armor_visible = false;
    app.spin_once();
    app.spin_once();

    const auto log = app.uart.sent_log();
    expect_eq(static_cast<int>(log.size()), 2, "no-armor log size");
    if (log.size() >= 2) {
      expect(!log[0].cmd.control, "no-armor control[0]");
      expect(!log[1].cmd.control, "no-armor control[1]");
      expect_near(log[1].cmd.yaw, 0.0, "no-armor yaw");
    }
  }

  {
    standard_app::Application app;
    app.init();
    const std::string info = app.struct_info();
    expect(info.find("CameraDevice") != std::string::npos, "struct_info CameraDevice");
    expect(info.find("DetectorModule") != std::string::npos, "struct_info DetectorModule");
    expect(info.find("TrackerModule") != std::string::npos, "struct_info TrackerModule");
    expect(info.find("AimModule") != std::string::npos, "struct_info AimModule");
    expect(info.find("UartModule") != std::string::npos, "struct_info UartModule");
  }

  if (failures == 0) {
    std::printf("standard_pipeline_test: ok\n");
    return 0;
  }
  std::fprintf(stderr, "standard_pipeline_test: %d failure(s)\n", failures);
  return 1;
}
