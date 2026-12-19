#ifndef AUTO_BUFF__YOLO11_BUFF_HPP
#define AUTO_BUFF__YOLO11_BUFF_HPP
#include <yaml-cpp/yaml.h>

#include <filesystem>
#include <opencv2/opencv.hpp>
#include "methods/detector/yolo/trt_engine.hpp"
#if !defined(SP_NX)
#include <openvino/openvino.hpp>
#endif

#include <omniscope/omniscope.hpp>

namespace auto_buff
{
const std::vector<std::string> class_names = {"buff", "r"};

class YOLO11_BUFF
{
public:
  struct Object
  {
    cv::Rect_<float> rect;
    int label;
    float prob;
    std::vector<cv::Point2f> kpt;
  };

  YOLO11_BUFF(const std::string & model_path);

  // 使用NMS，用来获取多个框
  std::vector<Object> get_multicandidateboxes(cv::Mat & image);

  /// 原始输出和缩放因子必须来自同一次推理。
  struct Inference
  {
    cv::Mat output;
    float factor = 1;
    int64 start = 0;
  };

  /// 只做图像预处理和模型推理，不修改输入图像。
  Inference infer(const cv::Mat & image);

  /// 从原始张量解码置信度最高的候选框并绘制调试信息。
  static std::vector<Object> decode(const Inference & raw, cv::Mat & image);

  // 寻找置信度最高的框
  std::vector<Object> get_onecandidatebox(cv::Mat & image);

private:
#if defined(SP_NX)
  auto_aim::TrtEngine engine_;
#else
  ov::Core core;
  std::shared_ptr<ov::Model> model;
  ov::CompiledModel compiled_model;
  ov::InferRequest infer_request;
  ov::Tensor input_tensor;
#endif
  static constexpr int NUM_POINTS = 6;

  // 转换图像数据: 先转换元素类型, (可选)然后归一化到[0, 1], (可选)然后交换RB通道
  void convert(
    const cv::Mat & input, cv::Mat & output, const bool normalize, const bool exchangeRB) const;

#if !defined(SP_NX)
  float fill_tensor_data_image(ov::Tensor & input_tensor, const cv::Mat & input_image) const;
  void printInputAndOutputsInfo(const ov::Model & network);
#endif

  // 将image保存为"../result/$${programName}.jpg"
  static void save(const std::string & programName, const cv::Mat & image);
};
}  // namespace auto_buff
#endif