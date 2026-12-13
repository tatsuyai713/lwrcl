#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <utility>

namespace lwrcl
{
  enum class BufferKind { Host, SharedMemory, DmaBuf, HardwareBuffer };

  // Immutable CPU view. The shared pointer's deleter owns the allocation or
  // mapping, so the last consumer can return it to the originating pool.
  class BufferHandle
  {
    std::shared_ptr<const uint8_t> data_;
    size_t size_ = 0;
    int fd_ = -1;
    BufferKind kind_ = BufferKind::Host;

  public:
    BufferHandle() = default;
    BufferHandle(std::shared_ptr<const uint8_t> data, size_t size, int fd = -1,
                 BufferKind kind = BufferKind::Host)
        : data_(std::move(data)), size_(size), fd_(fd), kind_(kind)
    {
      if (size && !data_) throw std::invalid_argument("Missing buffer storage");
    }

    static BufferHandle take(std::unique_ptr<uint8_t[]> bytes, size_t size)
    {
      return {std::shared_ptr<const uint8_t>(bytes.release(), std::default_delete<uint8_t[]>()), size};
    }

    // Borrowed descriptor, valid only while a copy of this handle is alive.
    int descriptor() const { return data_ ? fd_ : -1; }
    BufferKind kind() const { return kind_; }
    const uint8_t *data() const { return data_.get(); }
    size_t size() const { return size_; }
  };
} // namespace lwrcl
