#pragma once

#include <chrono>
#include <cstdint>

namespace lwrcl
{
  enum class DeliveryPath { Middleware, InProcess, Uds, SharedMemory, DmaBuf };

  // rmw_message_info_t of rmw/types.h (timestamps in nanoseconds since the epoch).
  struct lwrcl_rmw_gid_t
  {
    const char *implementation_identifier = nullptr;
    uint8_t data[16] = {};
  };
  struct lwrcl_rmw_message_info_t
  {
    int64_t source_timestamp = 0;
    int64_t received_timestamp = 0;
    uint64_t publication_sequence_number = 0;
    uint64_t reception_sequence_number = 0;
    lwrcl_rmw_gid_t publisher_gid;
    bool from_intra_process = false;
  };

  // rclcpp::MessageInfo: get_rmw_message_info() gives rclcpp's view; the members are LWRCL's.
  // sequence_number is the publisher's sequence number (Zenoh: from the rmw_zenoh_cpp attachment);
  // publisher_gid is filled where the transport carries it (Zenoh), zero elsewhere.
  struct MessageInfo
  {
    std::chrono::system_clock::time_point source_timestamp;
    bool from_intra_process = false;
    std::chrono::system_clock::time_point received_timestamp{};
    uint64_t sequence_number = 0;
    DeliveryPath delivery_path = DeliveryPath::Middleware;
    uint8_t publisher_gid[16] = {};

    // By value (rclcpp returns a reference to its member): bind it to a const reference or a copy.
    lwrcl_rmw_message_info_t get_rmw_message_info() const
    {
      lwrcl_rmw_message_info_t info;
      info.source_timestamp = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                  source_timestamp.time_since_epoch()).count();
      info.received_timestamp = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                    received_timestamp.time_since_epoch()).count();
      info.publication_sequence_number = sequence_number;
      info.from_intra_process = from_intra_process;
      for (int i = 0; i < 16; ++i) info.publisher_gid.data[i] = publisher_gid[i];
      return info;
    }
  };

  enum class WaitResultKind
  {
    Ready,
    Timeout,
    Error,
    Empty,   // rclcpp: waited on an empty wait set
    Invalid  // rclcpp: the wait result was invalidated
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

using rmw_message_info_t = lwrcl::lwrcl_rmw_message_info_t;
using rmw_gid_t = lwrcl::lwrcl_rmw_gid_t;
