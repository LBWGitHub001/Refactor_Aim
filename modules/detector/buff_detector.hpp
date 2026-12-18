#pragma once

#include <memory>
#include <string>
#include <utility>

#include "modules/auto_buff/buff_detector.hpp"
#include "modules/detector/buff_frame.hpp"
#include "modules/tact.hpp"

namespace modules
{
template <typename App>
struct BuffDetector;

/// 在应用启动时加载模型，导出组件树不依赖推理设备。
template <typename App>
struct BuffYOLOProcess : tact::Process<BuffDetector<App>>
{
  using tact::Process<BuffDetector<App>>::Process;
  std::unique_ptr<auto_buff::YOLO11_BUFF> model;

  void start(const std::string & path) { model = std::make_unique<auto_buff::YOLO11_BUFF>(path); }

  auto_buff::YOLO11_BUFF::Inference apply(const cv::Mat & image)
  {
    if (!model) return {};
    return model->infer(image);
  }
};

/// 解码关键点并关联旋转中心，历史只属于当前检测模块。
template <typename App>
struct BuffPostProcess : tact::Process<BuffDetector<App>>
{
  using tact::Process<BuffDetector<App>>::Process;
  auto_buff::BuffPostProcessor processor;

  BuffFrame apply(ImageFrame image, const auto_buff::YOLO11_BUFF::Inference & raw)
  {
    auto candidates = auto_buff::YOLO11_BUFF::decode(raw, image.img);
    auto rune = processor.assemble(image.img, candidates);
    return {std::move(image), std::move(rune)};
  }
};

/// 同一线程串行执行两个阶段，跨模块只传递完整的观测帧。
template <typename App>
struct BuffDetector : tact::Module<
                        App, tact::InputTrigger<CamToDet>, tact::InPort<ImageFrame, CamToDet>,
                        tact::OutPort<BuffFrame, BuffToTrack>>
{
  using Base = tact::Module<
    App, tact::InputTrigger<CamToDet>, tact::InPort<ImageFrame, CamToDet>,
    tact::OutPort<BuffFrame, BuffToTrack>>;
  using typename Base::Port;
  explicit BuffDetector(App & app) : Base(app), yolo(*this), post(*this) {}
  BuffYOLOProcess<App> yolo;
  BuffPostProcess<App> post;

  void start(const std::string & path) { yolo.start(path); }

  void run() override
  {
    if (const auto * frame = this->Port::template get<CamToDet>()) {
      auto raw = yolo.apply(frame->img);
      this->Port::template send<BuffToTrack>(post.apply(*frame, raw));
    }
  }
};
}  // namespace modules
