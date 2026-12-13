#pragma once

#include <cstddef>
#include <stdexcept>

namespace lwrcl::native
{
  enum class Route { Local, Auto, Datagram, SharedMemory };

  inline constexpr size_t inline_payload_limit = 4096;
  inline constexpr size_t packet_limit = 32768;
  inline constexpr size_t header_size = 5; // storage tag + uint32_t payload length

  // Applies only to other contexts. Readers in the publishing context always
  // get the same shared_ptr, independent of the configured IPC route.
  inline Route select_route(Route policy, size_t payload_size, size_t metadata_size, bool has_fd)
  {
    if (policy == Route::Local) return Route::Local;
    if (metadata_size > packet_limit - header_size)
      throw std::length_error("IPC metadata exceeds 32 KiB");
    if (!payload_size && policy == Route::SharedMemory)
      throw std::length_error("SHM requires a non-empty payload");
    if (!payload_size) return Route::Datagram;
    const bool fits = payload_size <= packet_limit - header_size - metadata_size;
    if (policy == Route::Datagram && !fits)
      throw std::length_error("Datagram route exceeds 32 KiB");
    if (policy != Route::Auto) return policy;
    if (has_fd || payload_size > inline_payload_limit || !fits) return Route::SharedMemory;
    return Route::Datagram;
  }
} // namespace lwrcl::native
