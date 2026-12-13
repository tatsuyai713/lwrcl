#pragma once

#include <memory>
#include <mutex>
#include <stdexcept>
#include <vector>

namespace lwrcl
{
  // Slots remain checked out until every read-only subscriber has finished.
  // Reuse preserves the previous contents, so writers must fill the sample.
  template <class T>
  class MessagePool
  {
    struct State
    {
      std::mutex mutex;
      std::vector<std::unique_ptr<T>> available;
    };
    std::shared_ptr<State> state_ = std::make_shared<State>();

  public:
    explicit MessagePool(size_t capacity)
    {
      if (!capacity) throw std::invalid_argument("Empty message pool");
      state_->available.reserve(capacity);
      while (state_->available.size() < capacity)
        state_->available.push_back(std::make_unique<T>());
    }

    std::shared_ptr<T> try_borrow()
    {
      std::unique_lock<std::mutex> lock(state_->mutex);
      if (state_->available.empty()) return {};
      auto slot = std::move(state_->available.back());
      state_->available.pop_back();
      lock.unlock();
      return std::shared_ptr<T>(slot.release(), [state = state_](T *value) {
        std::lock_guard<std::mutex> guard(state->mutex);
        state->available.emplace_back(value);
      });
    }
  };
} // namespace lwrcl
