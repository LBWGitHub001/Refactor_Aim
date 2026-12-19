#ifndef AUTO_BUFF_BUFF_DETECTOR_HPP
#define AUTO_BUFF_BUFF_DETECTOR_HPP

#include <yaml-cpp/yaml.h>

#include <deque>
#include <optional>

#include "methods/detector/buff/buff_type.hpp"
#include "tools/img_tools.hpp"
#include "methods/detector/buff/yolo11_buff.hpp"
const int LOSE_MAX = 20;  // 丢失的阙值
namespace auto_buff
{
/// 跨帧保存旋转中心匹配和丢失计数，每个检测模块独占一个实例。
class BuffPostProcessor
{
public:
  std::optional<PowerRune> assemble(
    cv::Mat & image, const std::vector<YOLO11_BUFF::Object> & results);

protected:
  void handle_img(const cv::Mat & bgr_img, cv::Mat & dilated_img);

  cv::Point2f get_r_center(std::vector<FanBlade> & fanblades, cv::Mat & bgr_img);

  void handle_lose();

  Track_status status_ = LOSE;
  int lose_ = 0;  // 丢失的次数
  std::optional<PowerRune> last_powerrune_ = std::nullopt;
};
class Buff_Detector : public BuffPostProcessor
{
public:
  Buff_Detector(const std::string & model_path);

  std::optional<PowerRune> detect_24(cv::Mat & bgr_img);

  std::optional<PowerRune> detect(cv::Mat & bgr_img);

  std::optional<PowerRune> detect_debug(cv::Mat & bgr_img, cv::Point2f v);

private:
  YOLO11_BUFF MODE_;
};
}  // namespace auto_buff
#endif  // DETECTOR_HPP