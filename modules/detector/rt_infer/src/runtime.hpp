#ifndef RT_INFER__RUNTIME_HPP
#define RT_INFER__RUNTIME_HPP

#include <memory>
#include <string>

#include <opencv2/core.hpp>

namespace rt_infer
{

class Runtime
{
public:
  virtual ~Runtime() = default;
  virtual void load(const std::string & path) = 0;
  virtual cv::Mat infer_nchw(const float * data, int c, int h, int w) = 0;
};

std::unique_ptr<Runtime> make_runtime();

}  // namespace rt_infer

#endif
