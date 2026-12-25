#ifndef TOOLS__CHECKS_HPP
#define TOOLS__CHECKS_HPP

#include <cmath>

#if defined(AUTO_AIM_WITH_OMNISCOPE)
#include <omniscope/omniscope.hpp>
#else
namespace omniscope
{
template <typename... Args>
inline void log(Args &&...)
{
}
}  // namespace omniscope
#endif

/// @file checks.hpp
/// @brief 全链路的运行期契约检查（不依赖 RemoteLogger，在 Release 下仍生效）。
namespace tools
{

inline bool check_report(bool ok, const char * what, const char * file, int line)
{
  if (ok) return true;
  omniscope::log("ERROR", "[CHECK] {} ({}:{})", what, file, line);
  return false;
}

inline bool check_finite(double v, const char * what, const char * file, int line)
{
  if (std::isfinite(v)) return true;
  omniscope::log("ERROR", "[CHECK] non-finite {} = {} ({}:{})", what, v, file, line);
  return false;
}

}  // namespace tools

#define SP_CHECK(cond) ::tools::check_report(static_cast<bool>(cond), #cond, __FILE__, __LINE__)
#define SP_CHECK_FINITE(v, what) ::tools::check_finite(static_cast<double>(v), what, __FILE__, __LINE__)

#endif  // TOOLS__CHECKS_HPP
