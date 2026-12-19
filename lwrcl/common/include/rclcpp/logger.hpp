#pragma once

#include "../logger.hpp"

namespace rclcpp
{
  using Logger = lwrcl::Logger;
  inline Logger get_logger(const std::string &name)
  {
    return Logger(name);
  }
} // namespace rclcpp
