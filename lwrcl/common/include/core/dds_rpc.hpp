#pragma once

#include <atomic>
#include <cstdint>
#include <type_traits>
#include <utility>

// rmw_request_id_t of rmw/types.h, for service callbacks that take the request header.
struct rmw_request_id_t
{
  int8_t writer_guid[16];
  int64_t sequence_number;
};

namespace lwrcl::core
{
  // Backends without wire identities must deliver responses in request order.
  template<class Reader, class = void>
  struct DdsRpc
  {
    using Identity = int64_t;
    static constexpr bool correlated = false;

    template<class Callback>
    static auto on_request(Callback callback)
    {
      return [callback = std::move(callback)](auto request) {
        static std::atomic<int64_t> next{1};
        callback(std::move(request), next.fetch_add(1, std::memory_order_relaxed));
      };
    }

    template<class Callback>
    static auto on_response(Callback callback)
    {
      return [callback = std::move(callback)](auto response) { callback(std::move(response), 0); };
    }

    static rmw_request_id_t header(Identity id) { return {{}, id}; }
    static Identity identity(const rmw_request_id_t &header) { return header.sequence_number; }

    template<class Writer, class Response>
    static void reply(Writer &writer, const Response &response, Identity)
    {
      writer.publish(response);
    }
  };

  template<class Reader>
  struct DdsRpc<Reader, std::void_t<typename Reader::Rpc>> : Reader::Rpc {};
}
