#ifndef LWRCL_SERIALIZED_MESSAGE_HPP_
#define LWRCL_SERIALIZED_MESSAGE_HPP_

#include <cstddef>
#include <cstring>
#include <memory>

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
    SerializedMessage() : data_{nullptr, 0, 0}, owned_buffer_() {}

    explicit SerializedMessage(size_t initial_capacity) : data_{nullptr, 0, 0}, owned_buffer_()
    {
      if (initial_capacity > 0)
      {
        owned_buffer_ = std::make_unique<char[]>(initial_capacity);
        data_.buffer = owned_buffer_.get();
        data_.capacity = initial_capacity;
      }
    }

    SerializedMessage(const SerializedMessage &other) : data_{nullptr, 0, 0}, owned_buffer_()
    {
      if (other.data_.length > 0 && other.data_.buffer != nullptr)
      {
        owned_buffer_ = std::make_unique<char[]>(other.data_.length);
        data_.buffer = owned_buffer_.get();
        std::memcpy(data_.buffer, other.data_.buffer, other.data_.length);
        data_.length = other.data_.length;
        data_.capacity = other.data_.length;
      }
    }

    SerializedMessage(const lwrcl_serialized_message_t &other) : data_{nullptr, 0, 0}, owned_buffer_()
    {
      if (other.length > 0 && other.buffer != nullptr)
      {
        owned_buffer_ = std::make_unique<char[]>(other.length);
        data_.buffer = owned_buffer_.get();
        std::memcpy(data_.buffer, other.buffer, other.length);
        data_.length = other.length;
        data_.capacity = other.length;
      }
    }

    SerializedMessage(SerializedMessage &&other) noexcept
        : data_(other.data_), owned_buffer_(std::move(other.owned_buffer_))
    {
      if (owned_buffer_)
      {
        data_.buffer = owned_buffer_.get();
      }
      other.data_.buffer = nullptr;
      other.data_.length = 0;
      other.data_.capacity = 0;
    }

    SerializedMessage(lwrcl_serialized_message_t &&other) noexcept : data_{nullptr, 0, 0}, owned_buffer_()
    {
      if (other.buffer != nullptr && other.capacity > 0)
      {
        owned_buffer_.reset(other.buffer);
        data_.buffer = owned_buffer_.get();
        data_.length = other.length;
        data_.capacity = other.capacity;
      }
      other.buffer = nullptr;
      other.length = 0;
      other.capacity = 0;
    }

    ~SerializedMessage() = default;

    // Strong exception-safe copy assignment (allocates before releasing old buffer)
    SerializedMessage &operator=(const SerializedMessage &other)
    {
      if (this != &other)
      {
        if (other.data_.length == 0 || other.data_.buffer == nullptr)
        {
          owned_buffer_.reset();
          data_.buffer = nullptr;
          data_.length = 0;
          data_.capacity = 0;
          return *this;
        }
        if (owned_buffer_ && data_.capacity >= other.data_.length)
        {
          std::memcpy(data_.buffer, other.data_.buffer, other.data_.length);
          data_.length = other.data_.length;
        }
        else
        {
          auto new_buf = std::make_unique<char[]>(other.data_.length);
          std::memcpy(new_buf.get(), other.data_.buffer, other.data_.length);
          owned_buffer_ = std::move(new_buf);
          data_.buffer = owned_buffer_.get();
          data_.length = other.data_.length;
          data_.capacity = other.data_.length;
        }
      }
      return *this;
    }

    SerializedMessage &operator=(const lwrcl_serialized_message_t &other)
    {
      if (other.length == 0 || other.buffer == nullptr)
      {
        owned_buffer_.reset();
        data_.buffer = nullptr;
        data_.length = 0;
        data_.capacity = 0;
        return *this;
      }
      if (data_.buffer != other.buffer)
      {
        if (owned_buffer_ && data_.capacity >= other.length)
        {
          std::memcpy(data_.buffer, other.buffer, other.length);
          data_.length = other.length;
        }
        else
        {
          auto new_buf = std::make_unique<char[]>(other.length);
          std::memcpy(new_buf.get(), other.buffer, other.length);
          owned_buffer_ = std::move(new_buf);
          data_.buffer = owned_buffer_.get();
          data_.length = other.length;
          data_.capacity = other.length;
        }
      }
      return *this;
    }

    SerializedMessage &operator=(SerializedMessage &&other) noexcept
    {
      if (this != &other)
      {
        data_ = other.data_;
        owned_buffer_ = std::move(other.owned_buffer_);
        if (owned_buffer_)
        {
          data_.buffer = owned_buffer_.get();
        }
        other.data_.buffer = nullptr;
        other.data_.length = 0;
        other.data_.capacity = 0;
      }
      return *this;
    }

    SerializedMessage &operator=(lwrcl_serialized_message_t &&other) noexcept
    {
      if (data_.buffer != other.buffer)
      {
        if (other.buffer != nullptr && other.capacity > 0)
        {
          owned_buffer_.reset(other.buffer);
          data_.buffer = owned_buffer_.get();
          data_.length = other.length;
          data_.capacity = other.capacity;
        }
        else
        {
          owned_buffer_.reset();
          data_.buffer = nullptr;
          data_.length = 0;
          data_.capacity = 0;
        }
        other.buffer = nullptr;
        other.length = 0;
        other.capacity = 0;
      }
      return *this;
    }

    lwrcl_serialized_message_t &get_rcl_serialized_message() { return data_; }
    const lwrcl_serialized_message_t &get_rcl_serialized_message() const { return data_; }

    // Reference an external non-owned buffer (e.g. for zero-copy deserialization).
    void set_buffer(char *buffer, size_t length)
    {
      owned_buffer_.reset();
      data_.buffer = buffer;
      data_.length = length;
      data_.capacity = length;
    }

    bool owns_buffer() const { return static_cast<bool>(owned_buffer_); }
    size_t size() const { return data_.length; }
    size_t capacity() const { return data_.capacity; }

    // Ensures an owned writable buffer with at least `new_capacity` bytes.
    // Never mutates a non-owned external buffer in place.
    void reserve(size_t new_capacity)
    {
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
        data_.buffer = owned_buffer_.get();
        data_.capacity = alloc_size;
      }
    }

    lwrcl_serialized_message_t release_lwrcl_serialized_message()
    {
      lwrcl_serialized_message_t out = data_;
      if (owned_buffer_)
      {
        out.buffer = owned_buffer_.release();
      }
      data_.buffer = nullptr;
      data_.length = 0;
      data_.capacity = 0;
      return out;
    }

    // rclcpp's name of release_lwrcl_serialized_message(): the caller owns the returned buffer.
    lwrcl_serialized_message_t release_rcl_serialized_message() { return release_lwrcl_serialized_message(); }

  private:
    lwrcl_serialized_message_t data_;
    std::unique_ptr<char[]> owned_buffer_;
  };
} // namespace lwrcl

using rcl_serialized_message_t = lwrcl::lwrcl_serialized_message_t;

#endif // LWRCL_SERIALIZED_MESSAGE_HPP_
