#pragma once

#include <cstddef>
#include <memory>
#include <mutex>
#include <utility>
#include <vector>

namespace lwrcl::core
{
  // All changes and snapshot acquisition use the owning node's list mutex.
  // Append in registration order and traverse backwards to preserve push_front
  // semantics. A callback can add an entity without invalidating a current scan.
  template<class T>
  class EntityList
  {
    using Ptr = std::shared_ptr<T>;
    using Storage = std::vector<Ptr>;
    std::shared_ptr<Storage> entries_;
    mutable bool published_ = false;

  public:
    EntityList() = default;
    EntityList(const EntityList &) = delete;
    EntityList &operator=(const EntityList &) = delete;

    // Published storage stays immutable, even after its last reader exits.
    // The list mutex serializes publication with the next registration.
    std::shared_ptr<const Storage> publish() const
    {
      published_ = true;
      return entries_;
    }

    void push_front(Ptr entry)
    {
      if (!entries_) entries_ = std::make_shared<Storage>();
      else if (published_)
      {
        auto next = std::make_shared<Storage>();
        next->reserve(entries_->size() + 1);
        next->assign(entries_->begin(), entries_->end());
        entries_ = std::move(next);
      }
      published_ = false;
      entries_->push_back(std::move(entry));
    }

    void clear() { entries_.reset(); }
    void swap(EntityList &other) noexcept
    {
      entries_.swap(other.entries_);
      std::swap(published_, other.published_);
    }
    bool empty() const { return !entries_ || entries_->empty(); }
    size_t size() const { return entries_ ? entries_->size() : 0; }
    auto begin() const { return entries_ ? entries_->crbegin() : typename Storage::const_reverse_iterator{}; }
    auto end() const { return entries_ ? entries_->crend() : typename Storage::const_reverse_iterator{}; }
    const Ptr &operator[](size_t index) const { return (*entries_)[size() - index - 1]; }
  };

  template<class T>
  class EntitySnapshot
  {
    using Storage = std::vector<std::shared_ptr<T>>;
    std::shared_ptr<const Storage> entries_;

  public:
    EntitySnapshot(std::mutex &mutex, const EntityList<T> &entries)
    {
      std::lock_guard<std::mutex> lock(mutex);
      entries_ = entries.publish();
    }

    size_t size() const { return entries_ ? entries_->size() : 0; }
    bool empty() const { return size() == 0; }
    auto begin() const { return entries_ ? entries_->crbegin() : typename Storage::const_reverse_iterator{}; }
    auto end() const { return entries_ ? entries_->crend() : typename Storage::const_reverse_iterator{}; }
    const auto &operator[](size_t index) const { return (*entries_)[size() - index - 1]; }
  };

  template<class T, class Invoke>
  bool dispatch_entities(std::mutex &mutex, const EntityList<T> &entities, Invoke invoke)
  {
    bool did_work = false;
    const EntitySnapshot<T> snapshot(mutex, entities);
    for (const auto &entity : snapshot)
      if (entity && invoke(*entity)) did_work = true;
    return did_work;
  }
} // namespace lwrcl::core
