#ifndef LWRCL_CALLBACK_HELPERS_HPP_
#define LWRCL_CALLBACK_HELPERS_HPP_

#include <functional>
#include <memory>
#include <type_traits>
#include <utility>

namespace lwrcl
{
  namespace detail
  {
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
