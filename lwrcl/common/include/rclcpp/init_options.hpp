#pragma once

#include <cstddef>
#include <cstdlib>

namespace rclcpp
{
  class InitOptions
  {
  public:
    InitOptions() = default;
    virtual ~InitOptions() = default;

    bool auto_initialize_logging() const { return auto_initialize_logging_; }
    InitOptions &auto_initialize_logging(bool initialize_logging)
    {
      auto_initialize_logging_ = initialize_logging;
      return *this;
    }

    // ROS_DOMAIN_ID, or 0 when unset or invalid (as rcl's default).
    void use_default_domain_id()
    {
      domain_id_ = default_domain_id();
      explicit_domain_id_ = false;
    }
    void set_domain_id(size_t domain_id)
    {
      domain_id_ = domain_id;
      explicit_domain_id_ = true;
    }
    size_t get_domain_id() const { return explicit_domain_id_ ? domain_id_ : default_domain_id(); }

    // rclcpp keeps these in the Context; they are public members of InitOptions there too.
    bool shutdown_on_signal = true;

  private:
    static size_t default_domain_id()
    {
      const char *value = std::getenv("ROS_DOMAIN_ID");
      if (!value || !*value) return 0;
      char *end = nullptr;
      const unsigned long id = std::strtoul(value, &end, 10);
      return (end && *end == '\0') ? static_cast<size_t>(id) : 0;
    }

    bool auto_initialize_logging_ = true;
    size_t domain_id_ = 0;
    bool explicit_domain_id_ = false;
  };
} // namespace rclcpp
