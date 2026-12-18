#pragma once

#include <memory>
#include <string>
#include <utility>

#include "modules/auto_aim/multithread/mt_detector.hpp"
#include "modules/detector/armor_processes.hpp"

namespace modules::async_aim
{
using Detector = auto_aim::multithread::MultiThreadDetector;
struct Submitted
{
};

template <typename Parent>
struct InferenceProcess : tact::Process<Parent>
{
  using tact::Process<Parent>::Process;
  std::unique_ptr<Detector> detector;

  Detector & open(const std::string & path)
  {
    detector = std::make_unique<Detector>(path, true);
    return *detector;
  }

  Detector::Slot apply(const modules::ImageFrame & frame)
  {
    auto slot = detector->submit(frame.img, frame.timestamp);
    slot.id = frame.id;
    return slot;
  }
};

/// 在采集与后处理之间传递独立推理请求，允许下一帧并发提交。
template <typename App>
struct Submission
: tact::Module<
    App, tact::InputTrigger<modules::CamToDet>,
    tact::InPort<modules::ImageFrame, modules::CamToDet>, tact::OutPort<Detector::Slot, Submitted>>
{
  using Base = tact::Module<
    App, tact::InputTrigger<modules::CamToDet>,
    tact::InPort<modules::ImageFrame, modules::CamToDet>, tact::OutPort<Detector::Slot, Submitted>>;
  explicit Submission(App & app) : Base(app), inference(*this) {}
  InferenceProcess<Submission> inference;
  using typename Base::Port;

  Detector & start(const std::string & path) { return inference.open(path); }

  void run() override
  {
    if (const auto * image = this->Port::template get<modules::CamToDet>()) {
      this->Port::template send<Submitted>(inference.apply(*image));
    }
  }
};

/// 提交线程可继续处理下一帧，当前线程等待本帧的推理输出。
template <typename Parent>
struct ArmorYOLOProcess : tact::Process<Parent>
{
  using tact::Process<Parent>::Process;
  auto_aim::ArmorInference apply(Detector::Slot & slot) { return Detector::wait(slot); }
};

/// 异步装甲板检测的完成阶段。请求在解码结束前保持存活。
template <typename App>
struct ArmorDetector
: tact::Module<
    App, tact::InputTrigger<Submitted>, tact::InPort<Detector::Slot, Submitted>,
    tact::OutPort<ArmorFrame, DetToTarget>>
{
  using Base = tact::Module<
    App, tact::InputTrigger<Submitted>, tact::InPort<Detector::Slot, Submitted>,
    tact::OutPort<ArmorFrame, DetToTarget>>;
  using typename Base::Port;
  explicit ArmorDetector(App & app) : Base(app), yolo(*this), post(*this) {}
  ArmorYOLOProcess<ArmorDetector> yolo;
  ArmorPostProcess<ArmorDetector> post;
  auto_aim::YOLO * decoder = nullptr;

  void start(Detector & detector) { decoder = &detector.decoder(); }

  void run() override
  {
    if (const auto * request = this->Port::template get<Submitted>()) {
      auto slot = *request;
      auto raw = yolo.apply(slot);
      auto armors = post.apply(decoder, std::move(raw), slot.id);
      ArmorFrame out{{slot.img, slot.t, slot.id}, std::move(armors)};
      this->Port::template send<DetToTarget>(std::move(out));
    }
  }
};

}  // namespace modules::async_aim
