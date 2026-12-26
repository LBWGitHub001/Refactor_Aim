#include "modules/command_arbiter/command_arbiter.h"

namespace modules
{
ArbiterProcess::ArbiterProcess(CommandArbiterModule & parent) : Base(parent) {}

void ArbiterProcess::init()
{
  this->InitBus(gimbal);
}

void CommandArbiterModule::run()
{
  const auto mode = arbiter.current_mode();
  if (mode == io::GimbalMode::SMALL_BUFF || mode == io::GimbalMode::BIG_BUFF) {
    (void)this->template consume_handle<"ArmorCommand">();
    if (auto cmd = this->template consume_handle<"BuffCommand">()) {
      this->template send<"AimCommand">(cmd);
    }
    return;
  }

  if (mode == io::GimbalMode::IDLE) {
    (void)this->template consume_handle<"ArmorCommand">();
    (void)this->template consume_handle<"BuffCommand">();
    return;
  }

  (void)this->template consume_handle<"BuffCommand">();
  if (auto cmd = this->template consume_handle<"ArmorCommand">()) {
    this->template send<"AimCommand">(cmd);
  }
}
}  // namespace modules
