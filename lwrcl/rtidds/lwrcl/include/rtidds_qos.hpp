#pragma once

#include <dds/dds.hpp>
#include "qos.hpp"

namespace lwrcl::detail
{
  inline dds::core::Duration rti_duration(const RMWDuration &value)
  {
    if (value.is_infinite()) return dds::core::Duration::infinite();
    return dds::core::Duration(static_cast<int32_t>(value.sec), value.nsec);
  }

  template <class EndpointQoS>
  void apply_rti_qos(EndpointQoS &endpoint, const QoS &qos)
  {
    using namespace dds::core::policy;
    endpoint << (qos.get_history() == QoS::HistoryPolicy::KEEP_ALL
                     ? History::KeepAll() : History::KeepLast(::lwrcl::detail::dds_history_depth(qos)));
    endpoint << (qos.get_reliability() == QoS::ReliabilityPolicy::BEST_EFFORT
                     ? Reliability::BestEffort() : Reliability::Reliable());
    endpoint << (qos.get_durability() == QoS::DurabilityPolicy::VOLATILE
                     ? Durability::Volatile() : Durability::TransientLocal());
    if (!qos.get_deadline().is_infinite()) endpoint << Deadline(rti_duration(qos.get_deadline()));
    const auto lease = rti_duration(qos.get_liveliness_lease_duration());
    auto liveliness = qos.get_liveliness() == QoS::LivelinessPolicy::MANUAL_BY_TOPIC
                          ? Liveliness::ManualByTopic(lease) : Liveliness::Automatic();
    liveliness.lease_duration(lease);
    endpoint << liveliness;
  }
} // namespace lwrcl::detail
