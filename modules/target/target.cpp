#pragma once

// 由 target.h 包含。不要再包含该头文件：Clangd 把头文件当主 TU 时会重复定义。

namespace modules
{
void TargetModule::run()
{
  if (const auto * frame = this->template get<"ArmorObservations">()) {
    this->template send<"SelectedArmors">(select.apply(*frame));
  }
}
}  // namespace modules
