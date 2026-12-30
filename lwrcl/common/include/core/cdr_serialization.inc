  namespace cdr_compat
  {
    template <typename Fn>
    struct second_arg;

    template <typename C, typename A1, typename A2>
    struct second_arg<void (C::*)(A1, A2)>
    {
      using type = A2;
    };

    template <typename Stream>
    constexpr auto not_key_arg()
    {
      using key_arg_t = typename second_arg<decltype(&Stream::set_mode)>::type;
      if constexpr (std::is_same<key_arg_t, bool>::value)
      {
        return false;
      }
      else
      {
        return key_arg_t::not_key;
      }
    }
  } // namespace cdr_compat

  template <typename T>
  class Serialization
  {
  public:
    static void serialize_message(const T *message, SerializedMessage *serialized_message)
    {
      if (message == nullptr || serialized_message == nullptr)
      {
        throw std::invalid_argument("message and serialized_message must not be null");
      }

      const auto total = serialized_size(*message);
      serialized_message->reserve(total);
      auto &raw = serialized_message->get_rcl_serialized_message();
      serialize_into(*message, raw.buffer, total);
      raw.length = total;
    }

    static size_t serialized_size(const T &message)
    {
      using namespace org::eclipse::cyclonedds::core::cdr;
      basic_cdr_stream sizer(native_endian());
      if (!move(sizer, message, cdr_compat::not_key_arg<cdr_stream>()) ||
          sizer.position() > SIZE_MAX - 4)
        throw std::runtime_error("Failed to compute CDR serialized size");
      return sizer.position() + 4;
    }

    static void serialize_into(const T &message, char *buffer, size_t total)
    {
      using namespace org::eclipse::cyclonedds::core::cdr;
      if (!buffer || total < 4) throw std::invalid_argument("Invalid CDR buffer");
      write_cdr_header(buffer);
      basic_cdr_stream writer(native_endian());
      writer.set_buffer(buffer + 4, total - 4);
      if (!write(writer, message, cdr_compat::not_key_arg<cdr_stream>()) ||
          writer.position() != total - 4)
        throw std::runtime_error("Failed to serialize message to CDR");
    }

    static void deserialize_message(const SerializedMessage *serialized_message, T *message)
    {
      if (serialized_message == nullptr || message == nullptr)
      {
        throw std::invalid_argument("serialized_message and message must not be null");
      }
      const auto &raw = serialized_message->checked_buffer();
      deserialize_from_buffer(reinterpret_cast<const uint8_t *>(raw.buffer), raw.length, message);
    }

    // Serializes into a fresh buffer (4-byte encapsulation header + CDR payload).
    static std::vector<uint8_t> serialize_to_vector(const T &message)
    {
      std::vector<uint8_t> buf(serialized_size(message));
      serialize_into(message, reinterpret_cast<char *>(buf.data()), buf.size());
      return buf;
    }

    // Deserializes an encapsulated CDR buffer (header + payload).
    static void deserialize_from_buffer(const uint8_t *data, size_t length, T *message)
    {
      if (message == nullptr)
      {
        throw std::invalid_argument("message must not be null");
      }
      if (data == nullptr || length < 4)
      {
        throw std::runtime_error("CDR buffer is empty or truncated");
      }
      if (data[0] != 0 || data[1] > 1)
        throw std::runtime_error("Unsupported CDR encapsulation");
      if (length == 4)
      {
        // Only an empty IDL type can be represented by the header alone.
        if (serialized_size(T{}) != 4) throw std::runtime_error("CDR payload is missing");
        *message = T{};
        return;
      }

      using namespace org::eclipse::cyclonedds::core::cdr;
      const auto not_key = cdr_compat::not_key_arg<cdr_stream>();
      const endianness stream_endian =
          (data[1] & 0x01u) ? endianness::little_endian : endianness::big_endian;

      basic_cdr_stream reader(stream_endian);
      reader.set_buffer(const_cast<char *>(reinterpret_cast<const char *>(data)) + 4, length - 4);
      if (!read(reader, *message, not_key))
      {
        throw std::runtime_error("Failed to deserialize CDR message");
      }
    }

  private:
    static org::eclipse::cyclonedds::core::cdr::endianness native_endian()
    {
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
      return org::eclipse::cyclonedds::core::cdr::endianness::big_endian;
#else
      return org::eclipse::cyclonedds::core::cdr::endianness::little_endian;
#endif
    }

    static void write_cdr_header(char *buffer)
    {
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
      buffer[0] = 0x00;
      buffer[1] = 0x00;
#else
      buffer[0] = 0x00;
      buffer[1] = 0x01;
#endif
      buffer[2] = 0x00;
      buffer[3] = 0x00;
    }
  };
