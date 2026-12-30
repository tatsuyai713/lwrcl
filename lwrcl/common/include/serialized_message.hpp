#ifndef LWRCL_SERIALIZED_MESSAGE_HPP_
#define LWRCL_SERIALIZED_MESSAGE_HPP_

#include <cstddef>
#include <cstring>
#include <functional>
#include <memory>
#include <stdexcept>
#include <utility>

namespace lwrcl
{
  // rcl_serialized_message_t (rcutils_uint8_array_t): buffer_length / buffer_capacity are rcl's names
  // of length / capacity (the same storage).
  struct lwrcl_serialized_message_t
  {
    char *buffer;
    union
    {
      size_t length; // actual data size
      size_t buffer_length;
    };
    union
    {
      size_t capacity; // allocated buffer size
      size_t buffer_capacity;
    };
  };

  class SerializedMessage
  {
  public:
    SerializedMessage() = default;

    explicit SerializedMessage(size_t initial_capacity)
    {
      reserve(initial_capacity);
    }

    SerializedMessage(const SerializedMessage &other) : SerializedMessage(other.checked_buffer()) {}

    SerializedMessage(const lwrcl_serialized_message_t &other)
    {
      *this = other;
    }

    SerializedMessage(SerializedMessage &&other)
    {
      *this = std::move(other);
    }

    // Moving a standalone raw buffer transfers a new[] allocation. To transfer
    // from another SerializedMessage use release_rcl_serialized_message(), not
    // the borrowed reference returned by get_rcl_serialized_message().
    SerializedMessage(lwrcl_serialized_message_t &&other)
    {
      *this = std::move(other);
    }

    ~SerializedMessage() = default;

    // Strong exception-safe copy assignment (allocates before releasing old buffer)
    SerializedMessage &operator=(const SerializedMessage &other)
    {
      return *this = other.checked_buffer();
    }

    SerializedMessage &operator=(const lwrcl_serialized_message_t &other)
    {
      checked_buffer();
      if (&other == &data_) return *this;
      validate_source(other);

      // Copy capacity as well as length, including empty preallocated messages.
      if (owned_buffer_ && (capacity_ == other.capacity || contains(other.buffer)))
      {
        if (other.length) std::memmove(data_.buffer, other.buffer, other.length);
        data_.length = other.length;
      }
      else
      {
        SerializedMessage copy(other.capacity);
        if (other.length) std::memcpy(copy.data_.buffer, other.buffer, other.length);
        copy.data_.length = other.length;
        *this = std::move(copy);
      }
      return *this;
    }

    SerializedMessage &operator=(SerializedMessage &&other)
    {
      checked_buffer();
      if (this == &other) return *this;
      const auto &source = other.checked_buffer();
      if (!other.owned_buffer_) validate_source(source);
      if (!other.owned_buffer_ && contains(source.buffer))
      {
        // Keep ownership when the view points into our own allocation.
        set_buffer(source.buffer, source.length);
      }
      else
      {
        // A borrowed view can have spare capacity after its length was reduced.
        owned_buffer_ = std::move(other.owned_buffer_);
        bind(source.buffer, source.length, source.capacity);
      }
      other.bind(nullptr, 0, 0);
      return *this;
    }

    SerializedMessage &operator=(lwrcl_serialized_message_t &&other)
    {
      checked_buffer();
      if (&other == &data_) return *this;
      validate_source(other);
      if (contains(other.buffer))
      {
        // An interior pointer cannot be adopted with delete[]. Keep its owner.
        set_buffer(other.buffer, other.length);
      }
      else
      {
        owned_buffer_.reset(other.buffer);
        bind(other.buffer, other.length, other.capacity);
      }
      other = {nullptr, 0, 0};
      return *this;
    }

    // Callers may write bytes and length. Change the allocation only via
    // reserve(), set_buffer() or release_rcl_serialized_message().
    lwrcl_serialized_message_t &get_rcl_serialized_message() { return data_; }
    const lwrcl_serialized_message_t &get_rcl_serialized_message() const { return data_; }

    // Validate the caller-editable raw length before passing bytes to a codec.
    const lwrcl_serialized_message_t &checked_buffer() const
    {
      if (data_.buffer != base_ || data_.capacity != capacity_ || data_.length > capacity_)
        throw std::invalid_argument("Serialized message does not match its storage");
      return data_;
    }

    // Reference an external non-owned buffer (e.g. for zero-copy deserialization).
    void set_buffer(char *buffer, size_t length)
    {
      validate_source({buffer, length, length});
      if (contains(buffer))
      {
        auto *base = owned_buffer_.get();
        if (buffer != base && length) std::memmove(base, buffer, length);
        bind(base, length, capacity_);
        return;
      }
      owned_buffer_.reset();
      bind(buffer, length, length);
    }

    bool owns_buffer() const { return static_cast<bool>(owned_buffer_); }
    size_t size() const { return checked_buffer().length; }
    size_t capacity() const { return capacity_; }

    // Ensures an owned writable buffer with at least `new_capacity` bytes.
    // Never mutates a non-owned external buffer in place.
    void reserve(size_t new_capacity)
    {
      checked_buffer();
      if (new_capacity == 0)
      {
        return;
      }
      if (!owned_buffer_ || new_capacity > data_.capacity)
      {
        const size_t alloc_size = new_capacity > data_.capacity ? new_capacity : data_.capacity;
        auto new_buf = std::make_unique<char[]>(alloc_size);
        if (data_.buffer != nullptr && data_.length > 0)
        {
          std::memcpy(new_buf.get(), data_.buffer, data_.length);
        }
        owned_buffer_ = std::move(new_buf);
        bind(owned_buffer_.get(), data_.length, alloc_size);
      }
    }

    lwrcl_serialized_message_t release_lwrcl_serialized_message()
    {
      checked_buffer();
      // A released buffer must be safe to adopt with delete[], even for a borrowed view.
      if (!owned_buffer_)
      {
        if (data_.length) reserve(data_.length);
        else bind(nullptr, 0, 0);
      }
      lwrcl_serialized_message_t out = data_;
      if (owned_buffer_)
      {
        out.buffer = owned_buffer_.release();
      }
      bind(nullptr, 0, 0);
      return out;
    }

    // rclcpp's name of release_lwrcl_serialized_message(): the caller owns the returned buffer.
    lwrcl_serialized_message_t release_rcl_serialized_message() { return release_lwrcl_serialized_message(); }

  private:
    void bind(char *base, size_t length, size_t capacity) noexcept
    {
      base_ = base;
      capacity_ = capacity;
      data_ = {base, length, capacity};
    }

    bool contains(char *buffer) const noexcept
    {
      const std::less<char *> before;
      auto *base = owned_buffer_.get();
      return base && !before(buffer, base) && before(buffer, base + capacity());
    }

    void validate_source(const lwrcl_serialized_message_t &source) const
    {
      validate(source);
      if (!owned_buffer_) return;
      const auto *end = owned_buffer_.get() + capacity();
      if (source.buffer == end ||
          (contains(source.buffer) && source.capacity > static_cast<size_t>(end - source.buffer)))
        throw std::invalid_argument("Serialized message exceeds source allocation");
    }

    static void validate(const lwrcl_serialized_message_t &value)
    {
      if (value.length > value.capacity || (value.capacity && !value.buffer))
        throw std::invalid_argument("Invalid serialized message buffer");
    }

    // Never derive allocation bounds from the public, mutable raw descriptor.
    char *base_ = nullptr;
    size_t capacity_ = 0;
    lwrcl_serialized_message_t data_{nullptr, 0, 0};
    std::unique_ptr<char[]> owned_buffer_;
  };
} // namespace lwrcl

using rcl_serialized_message_t = lwrcl::lwrcl_serialized_message_t;

#endif // LWRCL_SERIALIZED_MESSAGE_HPP_
