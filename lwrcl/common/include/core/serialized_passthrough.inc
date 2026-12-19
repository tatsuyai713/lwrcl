  // Included inside namespace lwrcl after the primary Serialization template.
  // A SerializedMessage already holds CDR (4-byte encapsulation header + payload): it is copied
  // as is. Used by generic publishers and subscriptions (rclcpp::GenericPublisher and friends).
  template <>
  class Serialization<SerializedMessage>
  {
  public:
    static void serialize_message(const SerializedMessage *message, SerializedMessage *serialized_message)
    {
      if (message == nullptr || serialized_message == nullptr)
      {
        throw std::invalid_argument("message and serialized_message must not be null");
      }
      *serialized_message = *message;
    }

    static size_t serialized_size(const SerializedMessage &message) { return message.size(); }

    static void serialize_into(const SerializedMessage &message, char *buffer, size_t total)
    {
      const auto &raw = message.get_rcl_serialized_message();
      if (!buffer || total != raw.length) throw std::invalid_argument("Invalid CDR buffer");
      if (total) std::memcpy(buffer, raw.buffer, total);
    }

    static void deserialize_message(const SerializedMessage *serialized_message, SerializedMessage *message)
    {
      serialize_message(serialized_message, message);
    }

    static std::vector<uint8_t> serialize_to_vector(const SerializedMessage &message)
    {
      const auto &raw = message.get_rcl_serialized_message();
      if (!raw.buffer || raw.length == 0) return {};
      return std::vector<uint8_t>(raw.buffer, raw.buffer + raw.length);
    }

    static void deserialize_from_buffer(const uint8_t *data, size_t length, SerializedMessage *message)
    {
      if (message == nullptr) throw std::invalid_argument("message must not be null");
      if (data == nullptr || length < 4) throw std::runtime_error("CDR buffer is empty or truncated");
      message->reserve(length);
      auto &raw = message->get_rcl_serialized_message();
      std::memcpy(raw.buffer, data, length);
      raw.length = length;
    }
  };
