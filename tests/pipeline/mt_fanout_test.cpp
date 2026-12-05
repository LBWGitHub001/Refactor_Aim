#include <cstdio>

#include "apps/mt_standard/application.hpp"
#include "apps/sentry/application.hpp"
#include "types/mode.hpp"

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

}  // namespace

int main()
{
  {
    mt_standard_app::Application app;
    app.init();
    app.camera.pump = true;
    app.cboard.inject_mode(types::auto_aim);
    for (int i = 0; i < 3; ++i) {
      app.spin_once();
    }
    expect(app.camera_switch.to_aim.load() >= 3, "aim route");
    expect_eq(app.camera_switch.to_buff.load(), 0, "buff idle");
    expect(app.detector.runs.load() >= 3, "aim detector");
    expect_eq(app.buff_detector.runs.load(), 0, "buff detector idle");
    expect(app.uart.sent.load() >= 3, "aim uart");
  }

  {
    mt_standard_app::Application app;
    app.init();
    app.camera.pump = true;
    app.cboard.inject_mode(types::small_buff);
    for (int i = 0; i < 3; ++i) {
      app.spin_once();
    }
    expect(app.camera_switch.to_buff.load() >= 3, "buff route");
    expect_eq(app.detector.runs.load(), 0, "aim detector idle");
    expect(app.buff_detector.runs.load() >= 3, "buff detector");
    expect(app.uart.sent.load() >= 3, "buff uart");
    const auto last = app.uart.last_sent();
    expect(last.cmd.control, "buff control");
  }

  {
    sentry_app::Application app;
    app.init();
    app.camera.pump = true;
    app.usb0.pump = true;
    app.usb1.pump = true;
    app.usb0.armor_visible = true;
    app.omni0.inject_valid = true;
    for (int i = 0; i < 3; ++i) {
      app.spin_once();
    }
    expect(app.omni0.runs.load() >= 3, "omni0");
    expect(app.omni1.runs.load() >= 3, "omni1");
    expect(app.tracker.runs.load() >= 3, "tracker with omni bus");
    expect(app.uart.sent.load() >= 3, "sentry uart");
  }

  if (failures == 0) {
    std::printf("mt_fanout_test: ok\n");
    return 0;
  }
  std::fprintf(stderr, "mt_fanout_test: %d failure(s)\n", failures);
  return 1;
}
