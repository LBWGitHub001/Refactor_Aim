#include <stdexcept>
#include <string>

#include "methods/detector/buff/buff_detector.hpp"
#include "methods/detector/mt_detector.hpp"
#include "methods/detector/yolo.hpp"
#include "modules/params/assemble.hpp"
#include "tools/yaml.hpp"

namespace
{
void Check(bool ok, const std::string & message)
{
  if (!ok) throw std::runtime_error(message);
}

auto_aim::DetectParams detect_params(YAML::Node config, const std::string & yolo_name)
{
  config["yolo_name"] = yolo_name;
  return modules::assemble_detect(modules::ParamTable::from_yaml(config));
}
}  // namespace

int main()
{
  const auto path = tools::project_path("configs/sentry_src.yaml");
  auto config = tools::load(path);
  config["device"] = "CPU";
  cv::Mat image(360, 640, CV_8UC3, cv::Scalar::all(0));
  for (const std::string name : {"yolov5", "yolov8", "yolo11", "tup"}) {
    auto_aim::YOLO model(detect_params(config, name), false);
    auto raw = model.infer(image);
    Check(!raw.output.empty() && raw.output.u != nullptr, name + " 推理结果未持有数据");
    if (name == "tup") Check(raw.top == 91 && raw.left == 0, "TUP 补边未传递");
    Check(model.postprocess(raw, 1).empty(), name + " 空白图误检");
    auto empty = model.infer({});
    Check(model.postprocess(empty, 2).empty(), name + " 空帧重用了旧结果");
  }

  // 默认 TUP 的异步请求与同步检测必须使用相同的图像变换。
  using Async = auto_aim::multithread::MultiThreadDetector;
  Async async(detect_params(config, "tup"));
  cv::Mat pattern = image.clone();
  cv::randu(pattern, 0, 255);
  auto slot = async.submit(pattern, std::chrono::steady_clock::now());
  auto_aim::YOLO sync(detect_params(config, "tup"), false);
  auto reference = sync.infer(pattern);
  auto completed = Async::wait(slot);
  Check(
    completed.left == reference.left && completed.top == reference.top &&
      completed.scale == reference.scale && completed.output.size() == reference.output.size() &&
      cv::norm(completed.output, reference.output, cv::NORM_INF) < 0.01,
    "异步 TUP 与同步推理不一致");

  using Model = auto_buff::YOLO11_BUFF;
  Model buff(modules::assemble_buff_model(modules::ParamTable::from_yaml(config)).path);
  auto raw = buff.infer(image);
  Check(!raw.output.empty() && raw.output.u != nullptr, "能量机关推理输出无效");
  Check(Model::decode(raw, image).empty(), "能量机关空白图误检");
  auto_buff::BuffPostProcessor post;
  Check(!post.assemble(image, {}), "空观测应返回空结果");

  // 两个候选框共用图像缩放参数，只解码高分框的六个关键点。
  Model::Inference sample{cv::Mat::zeros(17, 2, CV_32F), 2.F, cv::getTickCount()};
  sample.output.at<float>(4, 0) = 0.8F;
  sample.output.at<float>(4, 1) = 0.9F;
  sample.output.at<float>(5, 1) = 13.F;
  sample.output.at<float>(6, 1) = 17.F;
  const auto boxes = Model::decode(sample, image);
  Check(
    boxes.size() == 1 && boxes.front().kpt.size() == 6 &&
      boxes.front().kpt.front() == cv::Point2f(26, 34),
    "候选框选择或坐标还原错误");
}
