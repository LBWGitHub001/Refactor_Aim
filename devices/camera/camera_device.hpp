#ifndef MODULES_CAMERA_CAMERA_MODULE_HPP
#define MODULES_CAMERA_CAMERA_MODULE_HPP

#include <memory>
#include <mutex>
#include <thread>

#ifdef AUTO_AIM_WITH_IO
#include "Driver/hikCamera/camera.hpp"
#endif
#include "modules/camera/frame.hpp"
#include "modules/params/assemble.hpp"
#include "modules/tact.hpp"

namespace modules
{

/// 相机 Device。自有线程反复调 `run()`：读一帧就 `send`，不等检测。
template <typename App>
struct CameraDevice : tact::Device<App, tact::OutPort<ImageFrame, CamToDet>>
{
  using Base = tact::Device<App, tact::OutPort<ImageFrame, CamToDet>>;
  using typename Base::GlobalAccess;
  using typename Base::Port;
  using TableBus = tact::GlobalBus<ParamTable, ParamTableTopic>;

  TableBus::ReadOnly table_;
  int next_id = 0;

  /// @param parent 装配根
  explicit CameraDevice(App & parent) : Base(parent) {}
  CameraDevice(const CameraDevice &) = delete;
  CameraDevice & operator=(const CameraDevice &) = delete;
  ~CameraDevice() { request_stop(); }

  void init() override
  {
    CREATE_GLOBAL_BUS(table_);
#if defined(AUTO_AIM_RUNTIME) && defined(AUTO_AIM_WITH_IO)
    // 只在运行目标打开外设，结构导出和离线测试仍完成参数绑定。
    impl_ = std::make_unique<io::Camera>(assemble_camera(table_.value()));
    worker_ = std::thread([this] {
      while (!this->stopping()) run();
    });
#endif
  }

  /// 一拍：读图并覆盖发给检测。
  void run() override
  {
#ifdef AUTO_AIM_WITH_IO
    if (impl_ == nullptr) {
      return;
    }
    ImageFrame frame;
    frame.id = next_id++;
    impl_->read(frame.img, frame.timestamp);
    if (this->stopping()) return;
    this->Port::template send<CamToDet>(std::move(frame));
#endif
  }

  /// 测试用：直接往端口塞一帧，不经过硬件。
  void inject(ImageFrame frame) { this->Port::template send<CamToDet>(std::move(frame)); }

  void request_stop() override
  {
    tact::IPlugin::request_stop();
    std::lock_guard<std::mutex> lock(join_mu_);
    if (worker_.joinable()) {
#ifdef AUTO_AIM_WITH_IO
      impl_->cancel_read();
#endif
      worker_.join();
    }
  }

private:
#ifdef AUTO_AIM_WITH_IO
  std::unique_ptr<io::Camera> impl_;
#endif
  std::mutex join_mu_;
  std::thread worker_;
};

}  // namespace modules

#endif  // MODULES_CAMERA_CAMERA_MODULE_HPP
