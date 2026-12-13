#pragma once

#include <chrono>
#include <cstdint>

namespace lwrcl
{
  enum class DeliveryPath { Middleware, InProcess, Uds, SharedMemory, DmaBuf };

  struct MessageInfo
  {
    std::chrono::system_clock::time_point source_timestamp;
    bool from_intra_process = false;
    std::chrono::system_clock::time_point received_timestamp{};
    uint64_t sequence_number = 0;
    DeliveryPath delivery_path = DeliveryPath::Middleware;
  };

  enum class WaitResultKind
  {
    Ready,
    Timeout,
    Error
  };

  class WaitResult
  {
  public:
    explicit WaitResult(WaitResultKind k) : kind_(k) {}
    WaitResultKind kind() const { return kind_; }

  private:
    WaitResultKind kind_;
  };
} // namespace lwrcl
