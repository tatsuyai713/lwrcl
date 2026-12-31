#pragma once

#include "lwrcl.hpp"
#include "transport/native_codec.hpp"

namespace lwrcl::native
{
  // Ask the IDL generator about the actual C++ layout. A bounded sequence
  // alone does not imply that its backing store is inside the object.
  template<class T>
  struct Codec<T, std::void_t<typename T::SharedPtr, typename T::ConstSharedPtr>>
  {
    static constexpr bool consumes_inline = true;
    static constexpr bool mapped =
#if defined(CYCLONEDDS_TOPIC_TOPICTRAITS_HPP_) || defined(LWRCL_NATIVE_RUNTIME)
        org::eclipse::cyclonedds::topic::TopicTraits<T>::isSelfContained() &&
        org::eclipse::cyclonedds::topic::TopicTraits<T>::isConstantSerializedSize() &&
        std::is_trivially_copyable_v<T> && std::is_standard_layout_v<T> && alignof(T) <= 4096;
#else
        // Fast DDS and RTI generate fixed-size structs whose members are all
        // inline values; trivially copyable implies no owning pointers.
        std::is_trivially_copyable_v<T> && std::is_standard_layout_v<T> && alignof(T) <= 4096;
#endif

#ifdef LWRCL_NATIVE_RUNTIME
#if defined(__has_builtin)
#if __has_builtin(__builtin_clear_padding)
    // Only a moved unique_ptr grants exclusive access to clear padding.
    static bool encode_owned(Packet &packet, T &value)
    {
      if constexpr (mapped)
      {
        if (select_route(packet.route, Serialization<T>::serialized_size(value),
                         packet.metadata.size() + 1, false) != Route::SharedMemory)
          return false;
        __builtin_clear_padding(&value);
        if (packet.reserve) packet.refill_size = sizeof(T);
        auto loan = packet.reserve ? packet.reserve->borrow(sizeof(T)) : nullptr;
        if (loan)
        {
          std::memcpy(loan->data(), &value, sizeof(T));
          packet.sealed = loan->seal();
          packet.sealed_size = sizeof(T);
        }
        else packet.payload = sealed_copy(reinterpret_cast<const uint8_t *>(&value), sizeof(T));
        return true;
      }
      return false;
    }
#endif
#endif
    static bool encode_mapped(Packet &packet, const T &value)
    {
      // Never expose caller padding. Keep CDR on compilers lacking padding cleanup.
#if defined(__has_builtin)
#if __has_builtin(__builtin_clear_padding)
      if constexpr (mapped && std::is_trivially_copy_constructible_v<T>)
      {
        if (select_route(packet.route, Serialization<T>::serialized_size(value),
                         packet.metadata.size() + 1, false) != Route::SharedMemory)
          return false;
        SharedLoan loan(sizeof(T));
        auto *copy = ::new (loan.data()) T(value);
        __builtin_clear_padding(copy);
        packet.payload = loan.commit();
        return true;
      }
#endif
#endif
      return false;
    }
#endif

    static void encode(Packet &packet, const T &value)
    {
#ifdef LWRCL_NATIVE_RUNTIME
      const auto size = Serialization<T>::serialized_size(value);
      if (select_route(packet.route, size, packet.metadata.size(), false) == Route::SharedMemory)
      {
        if (packet.reserve) packet.refill_size = size;
        auto loan = packet.reserve ? packet.reserve->borrow(size) : nullptr;
        if (!loan) loan = std::make_unique<SharedLoan>(size);
        Serialization<T>::serialize_into(value, reinterpret_cast<char *>(loan->data()), size);
        if (packet.reserve)
        {
          packet.sealed = loan->seal();
          packet.sealed_size = size;
        }
        else packet.payload = loan->commit();
        return;
      }
      // Keep short CDR data and its shared ownership in one allocation.
      struct alignas(uint32_t) InlineCdr { uint8_t data[128]; };
      if (size <= sizeof(InlineCdr::data))
      {
        auto bytes = std::make_shared<InlineCdr>();
        Serialization<T>::serialize_into(value, reinterpret_cast<char *>(bytes->data), size);
        packet.payload = {std::shared_ptr<const uint8_t>(bytes, bytes->data), size};
        return;
      }
      auto bytes = std::make_shared<SerializedMessage>(size);
      auto &raw = bytes->get_rcl_serialized_message();
      Serialization<T>::serialize_into(value, raw.buffer, size);
      raw.length = size;
#else
      auto bytes = std::make_shared<SerializedMessage>();
      Serialization<T>::serialize_message(&value, bytes.get());
#endif
      const auto &data = bytes->get_rcl_serialized_message();
      packet.payload = {std::shared_ptr<const uint8_t>(bytes,
          reinterpret_cast<const uint8_t *>(data.buffer)), data.length};
    }

    static std::shared_ptr<const T> decode(Reader &, const BufferHandle &buffer)
    {
      if (buffer.size() < 4) throw std::invalid_argument("Missing CDR encapsulation");
      auto value = std::make_shared<T>();
      try
      {
#ifdef LWRCL_NATIVE_RUNTIME
        Serialization<T>::deserialize_from_buffer(buffer.data(), buffer.size(), value.get());
#else
        SerializedMessage bytes(buffer.size());
        auto &data = bytes.get_rcl_serialized_message();
        std::memcpy(data.buffer, buffer.data(), buffer.size());
        data.length = buffer.size();
        Serialization<T>::deserialize_message(&bytes, value.get());
#endif
      }
      catch (const std::exception &e)
      {
        throw std::invalid_argument(e.what());
      }
      return value;
    }
  };
} // namespace lwrcl::native
