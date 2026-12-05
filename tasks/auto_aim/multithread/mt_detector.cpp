#include "mt_detector.hpp"

#include "tasks/auto_aim/trt_engine.hpp"
#include "tools/yaml.hpp"

namespace auto_aim
{
namespace multithread
{

MultiThreadDetector::MultiThreadDetector(const std::string & config_path, bool debug)
: yolo_(config_path, debug)
{
  auto yaml = tools::load(config_path);
  auto yolo_name = yaml["yolo_name"].as<std::string>();
  auto model_path = sp_model_path(tools::project_path(yaml[yolo_name + "_model_path"].as<std::string>()));
  device_ = yaml["device"].as<std::string>();

#if defined(SP_NX)
  engine_.load(model_path);
#else
  auto model = core_.read_model(model_path);
  ov::preprocess::PrePostProcessor ppp(model);
  auto & input = ppp.input();

  input.tensor()
    .set_element_type(ov::element::u8)
    .set_shape({1, 640, 640, 3})  // TODO
    .set_layout("NHWC")
    .set_color_format(ov::preprocess::ColorFormat::BGR);

  input.model().set_layout("NCHW");

  input.preprocess()
    .convert_element_type(ov::element::f32)
    .convert_color(ov::preprocess::ColorFormat::RGB)
    .scale(255.0);

  model = ppp.build();
  compiled_model_ = core_.compile_model(
    model, device_, ov::hint::performance_mode(ov::hint::PerformanceMode::THROUGHPUT));
#endif

  omniscope::log("INFO", "[MultiThreadDetector] initialized !");
}

void MultiThreadDetector::push(cv::Mat img, std::chrono::steady_clock::time_point t)
{
  auto x_scale = static_cast<double>(640) / img.rows;
  auto y_scale = static_cast<double>(640) / img.cols;
  auto scale = std::min(x_scale, y_scale);
  auto h = static_cast<int>(img.rows * scale);
  auto w = static_cast<int>(img.cols * scale);

  auto input = cv::Mat(640, 640, CV_8UC3, cv::Scalar(0, 0, 0));
  auto roi = cv::Rect(0, 0, w, h);
  cv::resize(img, input(roi), {w, h});

#if defined(SP_NX)
  Slot slot;
  slot.img = img.clone();
  slot.t = t;
  slot.output = engine_.infer_bgr_u8(input, true, true);
  queue_.push(std::move(slot));
#else
  auto infer_request = compiled_model_.create_infer_request();
  ov::Tensor input_tensor(ov::element::u8, {1, 640, 640, 3}, input.data);
  infer_request.set_input_tensor(input_tensor);
  infer_request.start_async();
  Slot slot;
  slot.img = img.clone();
  slot.t = t;
  slot.request = std::move(infer_request);
  queue_.push(std::move(slot));
#endif
}

std::tuple<std::list<Armor>, std::chrono::steady_clock::time_point> MultiThreadDetector::pop()
{
  auto slot = queue_.pop();
#if !defined(SP_NX)
  slot.request.wait();
  auto output_tensor = slot.request.get_output_tensor();
  auto output_shape = output_tensor.get_shape();
  cv::Mat output(output_shape[1], output_shape[2], CV_32F, output_tensor.data());
#else
  cv::Mat output = slot.output;
#endif
  auto x_scale = static_cast<double>(640) / slot.img.rows;
  auto y_scale = static_cast<double>(640) / slot.img.cols;
  auto scale = std::min(x_scale, y_scale);
  auto armors = yolo_.postprocess(scale, output, slot.img, 0);

  return {std::move(armors), slot.t};
}

std::tuple<cv::Mat, std::list<Armor>, std::chrono::steady_clock::time_point>
MultiThreadDetector::debug_pop()
{
  auto slot = queue_.pop();
#if !defined(SP_NX)
  slot.request.wait();
  auto output_tensor = slot.request.get_output_tensor();
  auto output_shape = output_tensor.get_shape();
  cv::Mat output(output_shape[1], output_shape[2], CV_32F, output_tensor.data());
#else
  cv::Mat output = slot.output;
#endif
  auto x_scale = static_cast<double>(640) / slot.img.rows;
  auto y_scale = static_cast<double>(640) / slot.img.cols;
  auto scale = std::min(x_scale, y_scale);
  auto armors = yolo_.postprocess(scale, output, slot.img, 0);

  return {slot.img, std::move(armors), slot.t};
}

}  // namespace multithread

}  // namespace auto_aim
