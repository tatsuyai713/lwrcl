#pragma once

#include "core/subscription_types.hpp"
#include <cstddef>
#include <deque>
#include <memory>
#include <optional>
#include <utility>

namespace lwrcl::core
{
  // Caller synchronizes access and supplies a fixed, positive history depth.
  // Keep the first sample inline. Release returned samples outside the lock
  // because their deleters can re-enter the subscription.
  template<class T, class Pointer = std::shared_ptr<T>>
  class MessageQueue
  {
  public:
    struct BufferedMessage
    {
      Pointer message;
      MessageInfo info;
    };

  private:
    BufferedMessage head;
    std::optional<std::deque<BufferedMessage>> tail;

  public:
    bool empty() const { return !head.message; }
    size_t size() const { return empty() ? 0 : 1 + (tail ? tail->size() : 0); }

    Pointer pop(MessageInfo &info)
    {
      info = head.info;
      auto message = std::move(head.message);
      if (tail && !tail->empty())
      {
        head = std::move(tail->front());
        tail->pop_front();
      }
      return message;
    }

    BufferedMessage pop()
    {
      BufferedMessage front;
      front.message = pop(front.info);
      return front;
    }

    Pointer push(Pointer &&message, const MessageInfo &info, size_t depth)
    {
      if (empty() || depth == 1)
      {
        using std::swap;
        swap(head.message, message);
        head.info = info;
        return std::move(message);
      }
      return push_tail({std::move(message), info}, depth);
    }

    Pointer push(BufferedMessage sample, size_t depth)
    {
      return push(std::move(sample.message), sample.info, depth);
    }

  private:
    Pointer push_tail(BufferedMessage sample, size_t depth)
    {
      if (!tail) tail.emplace();
      tail->push_back(std::move(sample));
      if (tail->size() >= depth) return pop().message;
      return {};
    }
  };
} // namespace lwrcl::core
