#include <fastdds/dds/core/status/StatusMask.hpp>
#include <fastdds/dds/domain/DomainParticipant.hpp>
#include <fastdds/dds/domain/DomainParticipantFactory.hpp>
#include <fastdds/dds/domain/DomainParticipantListener.hpp>
#include <fastdds/dds/subscriber/SampleInfo.hpp>
#include <fastdds/rtps/builtin/data/ParticipantBuiltinTopicData.hpp>
#include <fastdds/rtps/common/Guid.hpp>
#include <fastdds/rtps/participant/ParticipantDiscoveryInfo.hpp>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <mutex>
#include <thread>
#include <unordered_set>

using namespace eprosima::fastdds::dds;
using namespace eprosima::fastdds::rtps;

namespace
{
  std::atomic<bool> g_stop_requested{false};

  void signal_handler(int)
  {
    g_stop_requested.store(true, std::memory_order_release);
  }
} // namespace

// Non-allocating, truly noexcept FNV-1a hash over GUID bytes
struct GUIDHash
{
  std::size_t operator()(const GUID_t &guid) const noexcept
  {
    std::size_t h = 14695981039346656037ULL;
    for (std::size_t i = 0; i < 12; ++i)
    {
      h ^= static_cast<std::size_t>(guid.guidPrefix.value[i]);
      h *= 1099511628211ULL;
    }
    for (std::size_t i = 0; i < 4; ++i)
    {
      h ^= static_cast<std::size_t>(guid.entityId.value[i]);
      h *= 1099511628211ULL;
    }
    return h;
  }
};

struct GUIDEqual
{
  bool operator()(const GUID_t &lhs, const GUID_t &rhs) const noexcept
  {
    return lhs == rhs;
  }
};

class CustomParticipantListener : public DomainParticipantListener
{
public:
  void on_participant_discovery(
      DomainParticipant * /*participant*/,
      ParticipantDiscoveryStatus reason,
      const ParticipantBuiltinTopicData &info,
      bool &should_be_ignored) override
  {
    should_be_ignored = false;
    std::lock_guard<std::mutex> guard(mutex_);
    if (reason == ParticipantDiscoveryStatus::DISCOVERED_PARTICIPANT)
    {
      participants_.insert(info.guid);
      std::cout << "Participant discovered: " << info.guid << std::endl;
    }
    else if (reason == ParticipantDiscoveryStatus::REMOVED_PARTICIPANT ||
             reason == ParticipantDiscoveryStatus::DROPPED_PARTICIPANT)
    {
      participants_.erase(info.guid);
      std::cout << "Participant removed: " << info.guid << std::endl;
    }

    std::cout << "Number of participants: " << participants_.size() << std::endl;
  }

private:
  std::unordered_set<GUID_t, GUIDHash, GUIDEqual> participants_;
  std::mutex mutex_;
};

int main(int /*argc*/, char ** /*argv*/)
{
  std::signal(SIGINT, signal_handler);
  std::signal(SIGTERM, signal_handler);

  DomainParticipantQos participant_qos;
  participant_qos.name("MyParticipant");

  CustomParticipantListener listener;
  DomainParticipant *participant = DomainParticipantFactory::get_instance()->create_participant(
      0, participant_qos, &listener, StatusMask::all());

  if (participant == nullptr)
  {
    std::cerr << "Failed to create DomainParticipant" << std::endl;
    return 1;
  }

  while (!g_stop_requested.load(std::memory_order_acquire))
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  participant->set_listener(nullptr, StatusMask::none());
  participant->delete_contained_entities();
  DomainParticipantFactory::get_instance()->delete_participant(participant);
  return 0;
}
