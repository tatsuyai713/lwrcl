#pragma once

#include <cstdint>

namespace lwrcl
{
  class IPublisher
  {
  public:
    using SharedPtr = std::shared_ptr<IPublisher>;
    virtual ~IPublisher() = default;

    IPublisher(const IPublisher &) = delete;
    IPublisher &operator=(const IPublisher &) = delete;
    IPublisher(IPublisher &&) = default;
    IPublisher &operator=(IPublisher &&) = default;
    virtual int32_t get_subscriber_count() const = 0;

  protected:
    IPublisher() = default;
  };
} // namespace lwrcl
