#include "mt_detector.hpp"

#include "modules/detector/yolo/trt_engine.hpp"
#include "tools/yaml.hpp"

namespace auto_aim
{
namespace multithread
{

MultiThreadDetector::MultiThreadDetector(const std::string & config_path, bool debug)
: yolo_(tools::load(config_path).as<auto_aim::DetectParams>(), debug)
{
  auto yaml = tools::load(config_path);
  auto yolo_name = yaml["yolo_name"].as<std::string>();
  centered_ = yolo_name == "tup";
  input_size_ = centered_ || yolo_name == "yolov8" ? 416 : 640;
  auto model_path =
    sp_model_path(tools::project_path(yaml[yolo_name + "_model_path"].as<std::string>()));
  device_ = yaml["device"].as<std::string>();

#if defined(SP_NX)
  engine_.load(model_path);
#else
  auto model = core_.read_model(model_path);
  ov::preprocess::PrePostProcessor ppp(model);
  auto & input = ppp.input();

  const auto size = static_cast<size_t>(input_size_);
  input.tensor()
    .set_element_type(ov::element::u8)
    .set_shape({1, size, size, 3})
    .set_layout("NHWC")
    .set_color_format(ov::preprocess::ColorFormat::BGR);

  input.model().set_layout("NCHW");

  input.preprocess().convert_element_type(ov::element::f32);
  if (!centered_) {
    input.preprocess().convert_color(ov::preprocess::ColorFormat::RGB).scale(255.0);
  }

  model = ppp.build();
  compiled_model_ = core_.compile_model(
    model, device_, ov::hint::performance_mode(ov::hint::PerformanceMode::THROUGHPUT));
#endif

  omniscope::log("INFO", "[MultiThreadDetector] initialized !");
}

void MultiThreadDetector::push(cv::Mat img, std::chrono::steady_clock::time_point t)
{
  queue_.push(submit(img, t));
}

MultiThreadDetector::Slot MultiThreadDetector::submit(
  cv::Mat img, std::chrono::steady_clock::time_point t)
{
  Slot slot;
  slot.img = img.clone();
  slot.t = t;
  if (img.empty()) return slot;

  // TUP 使用居中灰色补边和原始 BGR，其余模型从左上角填充并归一化。
  slot.scale = static_cast<double>(input_size_) / std::max(img.rows, img.cols);
  const double rounding = centered_ ? 0.5 : 0.0;
  const int h = static_cast<int>(img.rows * slot.scale + rounding);
  const int w = static_cast<int>(img.cols * slot.scale + rounding);
  if (centered_) {
    slot.left = (input_size_ - w) / 2;
    slot.top = (input_size_ - h) / 2;
  }
#if defined(SP_NX)
  cv::Mat input(input_size_, input_size_, CV_8UC3);
#else
  const auto size = static_cast<size_t>(input_size_);
  ov::Tensor input_tensor(ov::element::u8, {1, size, size, 3});
  cv::Mat input(input_size_, input_size_, CV_8UC3, input_tensor.data());
#endif
  input.setTo(cv::Scalar::all(centered_ ? 114 : 0));
  cv::resize(img, input(cv::Rect(slot.left, slot.top, w, h)), {w, h});
#if defined(SP_NX)
  slot.output = engine_.infer_bgr_u8(input, !centered_, !centered_);
#else
  auto infer_request = compiled_model_.create_infer_request();
  infer_request.set_input_tensor(input_tensor);
  infer_request.start_async();
  slot.request = std::move(infer_request);
#endif
  return slot;
}

std::tuple<std::list<Armor>, std::chrono::steady_clock::time_point> MultiThreadDetector::pop()
{
  auto [image, armors, timestamp] = debug_pop();
  return {std::move(armors), timestamp};
}

std::tuple<cv::Mat, std::list<Armor>, std::chrono::steady_clock::time_point>
MultiThreadDetector::debug_pop()
{
  return resolve(queue_.pop());
}

std::tuple<cv::Mat, std::list<Armor>, std::chrono::steady_clock::time_point>
MultiThreadDetector::resolve(Slot slot)
{
  auto result = wait(slot);
  auto armors = yolo_.postprocess(result, slot.id);
  return {slot.img, std::move(armors), slot.t};
}

ArmorInference MultiThreadDetector::wait(Slot & slot)
{
  if (slot.img.empty()) return {};
#if !defined(SP_NX)
  slot.request.wait();
  auto output_tensor = slot.request.get_output_tensor();
  auto output_shape = output_tensor.get_shape();
  cv::Mat output(output_shape[1], output_shape[2], CV_32F, output_tensor.data());
#else
  cv::Mat output = slot.output;
#endif
  return {slot.scale, output, slot.img, slot.left, slot.top};
}

}  // namespace multithread

}  // namespace auto_aim
