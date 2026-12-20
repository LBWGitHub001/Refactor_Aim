#ifndef METHODS_PARAMS_MODEL_PARAMS_HPP
#define METHODS_PARAMS_MODEL_PARAMS_HPP

#include <string>

namespace modules
{

/// 能量机关模型路径，assemble 时换成工程根下的实际文件。
struct BuffModelParams
{
  std::string path;
};

}  // namespace modules

#endif  // METHODS_PARAMS_MODEL_PARAMS_HPP
