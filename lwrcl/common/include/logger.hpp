#ifndef LWRCL_LOGGER_HPP_
#define LWRCL_LOGGER_HPP_

#include <string>

namespace lwrcl
{
  enum LogLevel
  {
    DEBUG,
    INFO,
    WARN,
    ERROR
  };

  void log(LogLevel level, const char *format, ...);

  class Logger
  {
  public:
    explicit Logger(const std::string &node_name = "");
    void log(LogLevel level, const char *format, ...) const;
    const std::string &get_name() const { return node_name_; }

  private:
    std::string node_name_;
  };
} // namespace lwrcl

#endif // LWRCL_LOGGER_HPP_
