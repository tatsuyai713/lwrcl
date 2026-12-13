#pragma once

#include "memory/buffer_handle.hpp"
#include "transport/routing.hpp"
#include <cstring>
#include <string>
#include <type_traits>
#include <vector>

namespace lwrcl::native
{
  // Same-host, same-ABI wire format. Never serialize arbitrary struct padding,
  // pointers or container implementations.
  using Bytes = std::vector<uint8_t>;

  struct Packet
  {
    Bytes metadata;
    BufferHandle payload;
    Route route = Route::Auto; // Encoder hint, never transmitted.

    template <class T>
    void put(T value)
    {
      static_assert(std::is_arithmetic_v<T>);
      auto p = reinterpret_cast<const uint8_t *>(&value);
      metadata.insert(metadata.end(), p, p + sizeof(value));
    }

    void put(const std::string &value)
    {
      if (value.size() > 4096) throw std::length_error("Metadata string too long");
      put<uint32_t>(value.size());
      metadata.insert(metadata.end(), value.begin(), value.end());
    }
  };

  class Reader
  {
    const Bytes &bytes_;
    size_t pos_ = 0;

  public:
    explicit Reader(const Bytes &bytes) : bytes_(bytes) {}
    template <class T>
    T get()
    {
      static_assert(std::is_arithmetic_v<T>);
      if (sizeof(T) > bytes_.size() - pos_) throw std::invalid_argument("Short packet");
      T value;
      std::memcpy(&value, bytes_.data() + pos_, sizeof(value));
      pos_ += sizeof(value);
      return value;
    }

    bool matches(const std::string &expected)
    {
      auto n = get<uint32_t>();
      if (n > remaining()) throw std::invalid_argument("Short string");
      pos_ += n;
      return n == expected.size() && !std::memcmp(bytes_.data() + pos_ - n, expected.data(), n);
    }

    std::string string()
    {
      auto n = get<uint32_t>();
      if (n > bytes_.size() - pos_) throw std::invalid_argument("Short string");
      pos_ += n;
      return {reinterpret_cast<const char *>(bytes_.data() + pos_ - n), n};
    }

    size_t remaining() const { return bytes_.size() - pos_; }
  };

  template <class T, class Enable = void>
  struct Codec;

  template <class T>
  struct Codec<T, std::enable_if_t<std::is_arithmetic_v<T>>>
  {
    static void encode(Packet &p, const T &value)
    {
      p.payload = {std::shared_ptr<const uint8_t>(std::shared_ptr<void>{},
          reinterpret_cast<const uint8_t *>(&value)), sizeof(T)};
    }
    static T decode(Reader &, const BufferHandle &payload)
    {
      if (payload.size() != sizeof(T)) throw std::invalid_argument("Invalid scalar size");
      if constexpr (std::is_same_v<T, bool>) return *payload.data() != 0;
      T value;
      std::memcpy(&value, payload.data(), sizeof(T));
      return value;
    }
  };

  template <class T>
  struct Codec<T, std::enable_if_t<std::is_same_v<T, std::string> || std::is_same_v<T, Bytes>>>
  {
    static void encode(Packet &p, const T &value)
    {
      // Borrow for the duration of synchronous send only.
      if (!value.empty())
        p.payload = {std::shared_ptr<const uint8_t>(std::shared_ptr<void>{},
            reinterpret_cast<const uint8_t *>(value.data())), value.size()};
    }
    static T decode(Reader &, const BufferHandle &buffer)
    {
      if (!buffer.size()) return {};
      return T(buffer.data(), buffer.data() + buffer.size());
    }
  };

  template <>
  struct Codec<BufferHandle>
  {
    static void encode(Packet &packet, const BufferHandle &value) { packet.payload = value; }
    static BufferHandle decode(Reader &, const BufferHandle &buffer) { return buffer; }
  };

  // Short-lived decoders can share the receive buffer instead of copying.
  template <class T, class = void>
  inline constexpr bool consumes_inline = false;
  template <class T>
  inline constexpr bool consumes_inline<T, std::void_t<decltype(Codec<T>::consumes_inline)>> =
      Codec<T>::consumes_inline;

  template <class T, class = void>
  inline constexpr bool mapped_idl = false;
  template <class T>
  inline constexpr bool mapped_idl<T, std::void_t<decltype(Codec<T>::mapped)>> = Codec<T>::mapped;

  // A custom codec may support loaned messages without supporting mapped
  // copies of ordinary messages. Preserve its existing encode contract.
  template <class T, class = void>
  inline constexpr bool can_encode_mapped = false;
  template <class T>
  inline constexpr bool can_encode_mapped<T, std::void_t<decltype(Codec<T>::encode_mapped(
      std::declval<Packet &>(), std::declval<const T &>()))>> = mapped_idl<T>;

  template <class T, class = void>
  inline constexpr bool can_encode_owned = false;
  template <class T>
  inline constexpr bool can_encode_owned<T, std::void_t<decltype(Codec<T>::encode_owned(
      std::declval<Packet &>(), std::declval<T &>()))>> = mapped_idl<T>;

  template <class T>
  std::shared_ptr<const T> decode_sample(Reader &input, const BufferHandle &buffer)
  {
    auto decoded = Codec<T>::decode(input, buffer);
    if constexpr (std::is_same_v<decltype(decoded), std::shared_ptr<const T>>)
      return decoded;
    else
      return std::make_shared<const T>(std::move(decoded));
  }

  template <class T, class = void>
  inline constexpr bool has_codec = false;
  template <class T>
  inline constexpr bool has_codec<T, std::void_t<decltype(sizeof(Codec<T>))>> = true;
} // namespace lwrcl::native
