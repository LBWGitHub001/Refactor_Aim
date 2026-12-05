#ifndef MODULES_DETECTOR_MODULE_HPP
#define MODULES_DETECTOR_MODULE_HPP

#include <atomic>
#include <memory>
#include <string>
#include <utility>

#ifdef AUTO_AIM_WITH_INFER
#include <yaml-cpp/yaml.h>
#endif

#include "modules/topics.hpp"
#include "tact/tact.hpp"
#include "types/image_frame.hpp"

#ifdef AUTO_AIM_WITH_INFER
#include "tasks/auto_aim/yolo.hpp"
#endif


namespace modules
{

template <typename App, typename InTopic = CamToDet>
struct DetectorModule : tact::Module<
                          App,
                          tact::InputTrigger<InTopic>,
                          tact::InPort<types::ImageFrame, InTopic>,
                          tact::OutPort<ArmorFrame, DetToTrack>>
{
  using Base = tact::Module<
    App,
    tact::InputTrigger<InTopic>,
    tact::InPort<types::ImageFrame, InTopic>,
    tact::OutPort<ArmorFrame, DetToTrack>>;
  using typename Base::Port;

  std::atomic<int> runs{0};
  std::atomic<int> last_frame{-1};

  explicit DetectorModule(App & parent, std::string config_path = {})
  : Base(parent), config_path_(std::move(config_path))
  {}

  void init() override
  {
#ifdef AUTO_AIM_WITH_INFER
    if (!config_path_.empty()) {
      try {
        auto yaml = YAML::LoadFile(config_path_);
        if (yaml["yolo_name"]) {
          yolo_ = std::make_unique<auto_aim::YOLO>(config_path_, false);
        }
      } catch (...) {
        yolo_.reset();
      }
    }
#endif
  }

  void run() override
  {
    const types::ImageFrame * frame = this->Port::template get<InTopic>();
    if (frame == nullptr) {
      return;
    }
    ArmorFrame out;
    out.id = frame->id;
    out.timestamp = frame->timestamp;
#ifdef AUTO_AIM_WITH_INFER
    if (yolo_ != nullptr && !frame->img.empty()) {
      out.armors = yolo_->detect(frame->img, frame->id);
      out.valid = !out.armors.empty();
    }
#endif
    if (!out.valid && frame->armor_visible) {
      out.valid = true;
      out.yaw = 0.2;
      out.pitch = 0.1;
      out.distance = 3.0;
    }
    last_frame.store(out.id);
    runs.fetch_add(1);
    this->Port::template send<DetToTrack>(std::move(out));
  }

 private:
  std::string config_path_;
#ifdef AUTO_AIM_WITH_INFER
  std::unique_ptr<auto_aim::YOLO> yolo_;
#endif
};

}  // namespace modules

#endif  // MODULES_DETECTOR_MODULE_HPP
