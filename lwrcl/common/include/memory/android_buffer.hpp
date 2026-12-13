#pragma once

#include "memory/buffer_handle.hpp"
#include <android/hardware_buffer.h>
#include <system_error>

namespace lwrcl::native
{
  // Use a dedicated connected AF_UNIX socket. The producer must finish
  // writing before sending, or transfer its synchronization fence separately.
  inline void send_hardware_buffer(int socket, const AHardwareBuffer *buffer)
  {
    if (!buffer) throw std::invalid_argument("Missing AHardwareBuffer");
    int status = AHardwareBuffer_sendHandleToUnixSocket(buffer, socket);
    if (status) throw std::system_error(-status, std::generic_category(), "send AHardwareBuffer");
  }

  inline std::shared_ptr<AHardwareBuffer> receive_hardware_buffer(int socket)
  {
    AHardwareBuffer *buffer = nullptr;
    int status = AHardwareBuffer_recvHandleFromUnixSocket(socket, &buffer);
    if (status) throw std::system_error(-status, std::generic_category(), "receive AHardwareBuffer");
    return {buffer, AHardwareBuffer_release};
  }

  // Single-plane buffers allocated with CPU_READ_* usage. The acquire fence
  // is borrowed. Unlock synchronously when the last consumer releases its view.
  inline BufferHandle import_hardware_buffer(AHardwareBuffer *buffer, int fence = -1)
  {
    if (!buffer) throw std::invalid_argument("Missing AHardwareBuffer");
    AHardwareBuffer_Desc desc{};
    AHardwareBuffer_describe(buffer, &desc);
    size_t bytes = 0;
    switch (desc.format)
    {
      case AHARDWAREBUFFER_FORMAT_BLOB: bytes = desc.width; break;
      case AHARDWAREBUFFER_FORMAT_R8G8B8A8_UNORM:
      case AHARDWAREBUFFER_FORMAT_R8G8B8X8_UNORM: bytes = size_t(desc.stride) * desc.height * 4; break;
      default: throw std::invalid_argument("Unsupported AHardwareBuffer format");
    }
    if (desc.layers != 1) throw std::invalid_argument("Expected a single layer");
    void *ptr = nullptr;
    int status = AHardwareBuffer_lock(buffer, AHARDWAREBUFFER_USAGE_CPU_READ_RARELY,
                                      fence, nullptr, &ptr);
    if (status) throw std::system_error(-status, std::generic_category(), "AHardwareBuffer_lock");
    AHardwareBuffer_acquire(buffer);
    return {std::shared_ptr<const uint8_t>(static_cast<uint8_t *>(ptr), [buffer](const uint8_t *) {
              AHardwareBuffer_unlock(buffer, nullptr);
              AHardwareBuffer_release(buffer);
            }), bytes, -1, BufferKind::HardwareBuffer};
  }
} // namespace lwrcl::native
