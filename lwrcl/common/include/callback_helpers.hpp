#ifndef LWRCL_CALLBACK_HELPERS_HPP_
#define LWRCL_CALLBACK_HELPERS_HPP_

#include <functional>
#include <memory>
#include <type_traits>
#include <utility>

#include "core/subscription_types.hpp"

namespace lwrcl
{
  namespace detail
  {
    // The MessageInfo of the sample whose callback is running on this thread.
    // Backends that know it (Zenoh: shared memory or network) set it around the
    // call; elsewhere callbacks taking a MessageInfo get a default one.
    inline const MessageInfo *&current_message_info()
    {
      thread_local const MessageInfo *info = nullptr;
      return info;
    }

    class MessageInfoScope
    {
      const MessageInfo *previous_;

    public:
      explicit MessageInfoScope(const MessageInfo &info) : previous_(current_message_info())
      {
        current_message_info() = &info;
      }
      ~MessageInfoScope() { current_message_info() = previous_; }
      MessageInfoScope(const MessageInfoScope &) = delete;
      MessageInfoScope &operator=(const MessageInfoScope &) = delete;
    };

    inline const MessageInfo &message_info()
    {
      static const MessageInfo fallback{};
      const auto *info = current_message_info();
      return info ? *info : fallback;
    }

    template <typename T, typename CallbackT>
    std::function<void(std::shared_ptr<T>)> make_subscription_callback(CallbackT &&callback, int = 0)
    {
      using Callback = typename std::decay<CallbackT>::type;
      Callback cb(std::forward<CallbackT>(callback));
      if constexpr (std::is_invocable_v<Callback &, std::shared_ptr<T>>)
      {
        return [cb = std::move(cb)](std::shared_ptr<T> msg) mutable {
          cb(std::move(msg));
        };
      }
      else if constexpr (std::is_invocable_v<Callback &, std::shared_ptr<const T>>)
      {
        return [cb = std::move(cb)](std::shared_ptr<T> msg) mutable {
          cb(std::static_pointer_cast<const T>(msg));
        };
      }
      else if constexpr (std::is_invocable_v<Callback &, const T &>)
      {
        return [cb = std::move(cb)](std::shared_ptr<T> msg) mutable {
          cb(*msg);
        };
      }
      else if constexpr (std::is_invocable_v<Callback &, std::unique_ptr<T>>)
      {
        return [cb = std::move(cb)](std::shared_ptr<T> msg) mutable {
          cb(std::make_unique<T>(*msg));
        };
      }
      // rclcpp also accepts callbacks that take the sample's MessageInfo.
      else if constexpr (std::is_invocable_v<Callback &, std::shared_ptr<T>, const MessageInfo &>)
      {
        return [cb = std::move(cb)](std::shared_ptr<T> msg) mutable {
          cb(std::move(msg), message_info());
        };
      }
      else if constexpr (std::is_invocable_v<Callback &, std::shared_ptr<const T>, const MessageInfo &>)
      {
        return [cb = std::move(cb)](std::shared_ptr<T> msg) mutable {
          cb(std::static_pointer_cast<const T>(msg), message_info());
        };
      }
      else if constexpr (std::is_invocable_v<Callback &, const T &, const MessageInfo &>)
      {
        return [cb = std::move(cb)](std::shared_ptr<T> msg) mutable {
          cb(*msg, message_info());
        };
      }
      else
      {
        static_assert(std::is_invocable_v<Callback &, std::shared_ptr<T>>,
                      "Unsupported subscription callback signature");
        return {};
      }
    }
  } // namespace detail
} // namespace lwrcl

#endif // LWRCL_CALLBACK_HELPERS_HPP_
