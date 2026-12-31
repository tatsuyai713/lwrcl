#ifndef LWRCL_CALLBACK_HELPERS_HPP_
#define LWRCL_CALLBACK_HELPERS_HPP_

#include <functional>
#include <memory>
#include <type_traits>
#include <utility>

#include "core/subscription_types.hpp"
#include "serialized_message.hpp"

namespace lwrcl
{
  template <typename T>
  class Serialization;

  namespace detail
  {
    // rclcpp subscriptions of a typed topic may take the sample as a SerializedMessage.
    template <typename Callback>
    inline constexpr bool serialized_callback_v =
        std::is_invocable_v<Callback &, std::shared_ptr<const SerializedMessage>> ||
        std::is_invocable_v<Callback &, std::shared_ptr<const SerializedMessage>, const MessageInfo &> ||
        std::is_invocable_v<Callback &, const SerializedMessage &> ||
        std::is_invocable_v<Callback &, const SerializedMessage &, const MessageInfo &>;

    // Calls a SerializedMessage-taking callback with the CDR of msg (encapsulation header +
    // payload). The transport delivers typed samples, so they are serialized here again.
    template <typename T, typename Callback>
    void call_serialized(Callback &cb, const T &msg, const MessageInfo &info)
    {
      auto serialized = std::make_shared<SerializedMessage>();
      Serialization<T>::serialize_message(&msg, serialized.get());
      if constexpr (std::is_invocable_v<Callback &, std::shared_ptr<SerializedMessage>, const MessageInfo &> ||
                    std::is_invocable_v<Callback &, std::shared_ptr<const SerializedMessage>, const MessageInfo &>)
        cb(std::move(serialized), info);
      else if constexpr (std::is_invocable_v<Callback &, std::shared_ptr<const SerializedMessage>>)
        cb(std::move(serialized));
      else if constexpr (std::is_invocable_v<Callback &, const SerializedMessage &, const MessageInfo &>)
        cb(*serialized, info);
      else
        cb(*serialized);
    }

    // The MessageInfo of the sample whose callback is running on this thread.
    // Backends that know it (Zenoh: shared memory or network) set it around the
    // call; elsewhere callbacks taking a MessageInfo get a default one.
    inline const MessageInfo *&current_message_info()
    {
#if defined(LWRCL_ZENOH_PICO) && defined(__ZEPHYR__)
      // Pico dispatches callbacks only on its single application thread.
      static const MessageInfo *info = nullptr;
#else
      thread_local const MessageInfo *info = nullptr;
#endif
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

  // The sample a subscription callback is running with, when the callback took it as const
  // (ConstSharedPtr or const T&). A Native publisher handed that very object by const reference
  // (publish(*msg) in the callback, e.g. a bridge) shares it instead of copying it: the sample is
  // immutable, so this is not observable, and forwarding costs no allocation.
  // No copy of the shared pointer per callback: only its address is kept, read if a publisher asks.
  struct CurrentSample
  {
    const void *address = nullptr;
    const void *holder = nullptr;  // the callback's std::shared_ptr<U>
    std::shared_ptr<const void> (*share)(const void *holder) = nullptr;
  };
  inline CurrentSample *&current_sample()
  {
#if defined(LWRCL_ZENOH_PICO) && defined(__ZEPHYR__)
    static CurrentSample *sample = nullptr;
#else
    static thread_local CurrentSample *sample = nullptr;
#endif
    return sample;
  }
  class CurrentSampleScope
  {
    CurrentSample sample_;
    CurrentSample *previous_;

    template <class U>
    static std::shared_ptr<const void> share(const void *holder)
    {
      return *static_cast<const std::shared_ptr<U> *>(holder);
    }

  public:
    // message must outlive the scope (the callback's own parameter).
    template <class U>
    explicit CurrentSampleScope(const std::shared_ptr<U> &message)
        : sample_{message.get(), &message, &CurrentSampleScope::share<U>}, previous_(current_sample())
    {
      current_sample() = &sample_;
    }
    ~CurrentSampleScope() { current_sample() = previous_; }
    CurrentSampleScope(const CurrentSampleScope &) = delete;
    CurrentSampleScope &operator=(const CurrentSampleScope &) = delete;
  };
  // The running callback's sample as shared_ptr<const T> if message is that sample, else nullptr.
  template <class T>
  std::shared_ptr<const T> shared_current_sample(const T &message)
  {
    const auto *sample = current_sample();
    if (!sample || sample->address != static_cast<const void *>(&message)) return nullptr;
    return std::shared_ptr<const T>(sample->share(sample->holder), &message);
  }

    template <typename T, typename CallbackT>
    std::function<void(std::shared_ptr<T>)> make_subscription_callback(CallbackT &&callback, int = 0)
    {
      using Callback = typename std::decay<CallbackT>::type;
      Callback cb(std::forward<CallbackT>(callback));
      if constexpr (std::is_invocable_v<Callback &, std::shared_ptr<T>> &&
                    std::is_invocable_v<Callback &, std::shared_ptr<const T>>)
      {
        // ConstSharedPtr (a SharedPtr callback cannot take a const sample).
        return [cb = std::move(cb)](std::shared_ptr<T> msg) mutable {
          CurrentSampleScope sample(msg);
          cb(msg);  // not moved: the scope refers to msg
        };
      }
      else if constexpr (std::is_invocable_v<Callback &, std::shared_ptr<T>>)
      {
        return [cb = std::move(cb)](std::shared_ptr<T> msg) mutable {
          cb(std::move(msg));
        };
      }
      else if constexpr (std::is_invocable_v<Callback &, std::shared_ptr<const T>>)
      {
        return [cb = std::move(cb)](std::shared_ptr<T> msg) mutable {
          CurrentSampleScope sample(msg);
          cb(std::static_pointer_cast<const T>(msg));
        };
      }
      else if constexpr (std::is_invocable_v<Callback &, const T &>)
      {
        return [cb = std::move(cb)](std::shared_ptr<T> msg) mutable {
          CurrentSampleScope sample(msg);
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
          CurrentSampleScope sample(msg);
          cb(std::static_pointer_cast<const T>(msg), message_info());
        };
      }
      else if constexpr (std::is_invocable_v<Callback &, const T &, const MessageInfo &>)
      {
        return [cb = std::move(cb)](std::shared_ptr<T> msg) mutable {
          CurrentSampleScope sample(msg);
          cb(*msg, message_info());
        };
      }
      else if constexpr (std::is_invocable_v<Callback &, std::unique_ptr<T>, const MessageInfo &>)
      {
        return [cb = std::move(cb)](std::shared_ptr<T> msg) mutable {
          cb(std::make_unique<T>(*msg), message_info());
        };
      }
      else if constexpr (serialized_callback_v<Callback>)
      {
        return [cb = std::move(cb)](std::shared_ptr<T> msg) mutable {
          call_serialized<T>(cb, *msg, message_info());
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
