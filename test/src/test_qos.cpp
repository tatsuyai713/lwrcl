/**
 * @file test_qos.cpp
 * @brief Test: QoS class builder methods and RMW profile conversion
 *
 * Covers: QoS depth, keep_last, keep_all, reliability, durability,
 *         to_rmw_qos_profile, KeepLast, KeepAll
 */
#include <gtest/gtest.h>

#include "rclcpp/qos.hpp"

using QoS = lwrcl::QoS;

class QoSTest : public ::testing::Test {};

TEST_F(QoSTest, DefaultDepth) {
  QoS qos(10);
  EXPECT_EQ(qos.get_depth(), 10u);
  EXPECT_TRUE(qos.get_history() == QoS::HistoryPolicy::KEEP_LAST);
  EXPECT_TRUE(qos.get_reliability() == QoS::ReliabilityPolicy::RELIABLE);
  EXPECT_TRUE(qos.get_durability() == QoS::DurabilityPolicy::VOLATILE);
}

TEST_F(QoSTest, KeepAll) {
  QoS qos(10);
  qos.keep_all();
  EXPECT_TRUE(qos.get_history() == QoS::HistoryPolicy::KEEP_ALL);
}

TEST_F(QoSTest, ChainedSetters) {
  QoS qos(5);
  qos.reliability(QoS::ReliabilityPolicy::BEST_EFFORT)
     .durability(QoS::DurabilityPolicy::TRANSIENT_LOCAL)
     .keep_last(20);

  EXPECT_EQ(qos.get_depth(), 20u);
  EXPECT_TRUE(qos.get_reliability() == QoS::ReliabilityPolicy::BEST_EFFORT);
  EXPECT_TRUE(qos.get_durability() == QoS::DurabilityPolicy::TRANSIENT_LOCAL);
}

TEST_F(QoSTest, ToRMWProfile) {
  QoS qos(10);
  qos.reliability(QoS::ReliabilityPolicy::BEST_EFFORT);
  auto profile = qos.to_rmw_qos_profile();
  EXPECT_EQ(profile.depth, 10u);
  EXPECT_TRUE(profile.reliability == RMWQoSReliabilityPolicy::BEST_EFFORT);
}

TEST_F(QoSTest, KeepLastInitialization) {
  lwrcl::KeepLast kl(42);
  lwrcl::QoSInitialization init = kl;
  EXPECT_EQ(init.depth_, 42u);
  EXPECT_TRUE(init.history_ == RMWQoSHistoryPolicy::KEEP_LAST);
}

TEST_F(QoSTest, KeepAllInitialization) {
  lwrcl::KeepAll ka;
  lwrcl::QoSInitialization init = ka;
  EXPECT_TRUE(init.history_ == RMWQoSHistoryPolicy::KEEP_ALL);
}

TEST_F(QoSTest, ProfileIsLiveAndCopiesAreIndependent) {
  QoS qos(4);
  auto &profile = qos.get_rmw_qos_profile();
  profile.depth = 6;
  profile.reliability = RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT;
  EXPECT_EQ(qos.depth(), 6u);
  EXPECT_EQ(qos.get_reliability(), QoS::ReliabilityPolicy::BestEffort);
  const QoS copy = qos;
  qos.keep_all();
  EXPECT_EQ(profile.depth, 0u);
  EXPECT_EQ(copy.get_rmw_qos_profile().depth, 6u);
  EXPECT_EQ(qos, QoS(lwrcl::KeepAll()).best_effort());
}

TEST_F(QoSTest, SystemDefaultsPreserveRawPolicies) {
  const rclcpp::SystemDefaultsQoS qos;
  EXPECT_EQ(qos.history(), rclcpp::HistoryPolicy::KeepLast);
  EXPECT_EQ(qos.depth(), 0u);
  EXPECT_EQ(qos.reliability(), rclcpp::ReliabilityPolicy::SystemDefault);
  EXPECT_EQ(qos.durability(), rclcpp::DurabilityPolicy::SystemDefault);
  EXPECT_EQ(qos.liveliness(), rclcpp::LivelinessPolicy::SystemDefault);
  auto raw = rmw_qos_profile_system_default;
  EXPECT_EQ(qos, QoS(rclcpp::QoSInitialization::from_rmw(raw), raw));
  raw.history = RMW_QOS_POLICY_HISTORY_KEEP_ALL;
  raw.depth = 99;
  EXPECT_EQ(QoS(rclcpp::QoSInitialization::from_rmw(raw)).depth(), 0u);
  EXPECT_EQ(qos.get_depth(), 10u);
  EXPECT_EQ(qos.get_liveliness(), rclcpp::LivelinessPolicy::Automatic);
  EXPECT_TRUE(qos.get_deadline().is_infinite());
  EXPECT_EQ(lwrcl::qos_check_compatible(qos, qos).compatibility, rclcpp::QoSCompatibility::Warning);
}

TEST_F(QoSTest, DurationBounds) {
  EXPECT_EQ(RMWDuration(9223372036LL, 1).nanoseconds(), 9223372036000000001LL);
  EXPECT_EQ(RMWDuration(9223372036LL, 854775808).nanoseconds(), INT64_MAX);
  EXPECT_EQ(RMWDuration(INT64_MIN, 0).nanoseconds(), INT64_MIN);
  EXPECT_EQ(RMWDuration(-9223372037LL, 145224193).nanoseconds(), INT64_MIN + 1);
  EXPECT_EQ(rclcpp::Duration(INT64_MAX).to_rmw_time(), RMW_DURATION_INFINITE);
  EXPECT_THROW(QoS(10).deadline(std::chrono::seconds(-1)), std::runtime_error);
  EXPECT_EQ(QoS(10).deadline().nanoseconds(), 0);
}

TEST_F(QoSTest, DdsDepthIsCheckedBeforeNarrowing) {
  const size_t largest = INT32_MAX;
  EXPECT_EQ(lwrcl::detail::dds_history_depth(QoS(largest)), INT32_MAX);
  EXPECT_THROW(lwrcl::detail::dds_history_depth(QoS(largest + 1)), std::invalid_argument);
  EXPECT_EQ(lwrcl::detail::dds_history_depth(QoS(0)), 10);
  EXPECT_GT(lwrcl::detail::dds_history_depth(QoS().keep_all()), 0);
}

TEST_F(QoSTest, InitializationUsesJazzyFieldsAndIndependentCopies) {
  static_assert(std::is_base_of_v<rclcpp::QoSInitialization, rclcpp::KeepLast>);
  static_assert(std::is_base_of_v<rclcpp::QoSInitialization, rclcpp::KeepAll>);
  rclcpp::KeepLast last(0, false);
  EXPECT_EQ(last.history_policy, RMW_QOS_POLICY_HISTORY_KEEP_LAST);
  EXPECT_EQ(last.depth, 0u);
  auto copy = last;
  copy.depth = 12;
  EXPECT_EQ(copy.depth_, 12u);
  EXPECT_EQ(last.depth_, 0u);
  rclcpp::QoSInitialization init(RMW_QOS_POLICY_HISTORY_KEEP_LAST, 4, false);
  init = rclcpp::KeepAll();
  EXPECT_EQ(init.depth, 0u);
  EXPECT_EQ(init.history_, RMW_QOS_POLICY_HISTORY_KEEP_ALL);
  EXPECT_EQ(QoS(init).history(), rclcpp::HistoryPolicy::KeepAll);
  auto profile = rmw_qos_profile_unknown;
  profile.depth = 12;
  EXPECT_EQ(rclcpp::QoSInitialization::from_rmw(profile).depth, 12u);
  profile.history = static_cast<rmw_qos_history_policy_t>(99);
  EXPECT_THROW(rclcpp::QoSInitialization::from_rmw(profile), std::invalid_argument);
}

TEST_F(QoSTest, RmwPolicyNumbersAndProfileOrder) {
  const rmw_qos_profile_t profile{
      static_cast<rmw_qos_history_policy_t>(2), 0,
      static_cast<rmw_qos_reliability_policy_t>(2), static_cast<rmw_qos_durability_policy_t>(2),
      {1, 2}, {3, 4}, static_cast<rmw_qos_liveliness_policy_t>(3), {5, 6}, true};
  const QoS qos(rclcpp::QoSInitialization::from_rmw(profile), profile);
  EXPECT_EQ(qos.history(), rclcpp::HistoryPolicy::KeepAll);
  EXPECT_EQ(qos.reliability(), rclcpp::ReliabilityPolicy::BestEffort);
  EXPECT_EQ(qos.durability(), rclcpp::DurabilityPolicy::Volatile);
  EXPECT_EQ(qos.liveliness(), rclcpp::LivelinessPolicy::ManualByTopic);
  EXPECT_EQ(qos.deadline().nanoseconds(), 1000000002);
  EXPECT_EQ(qos.lifespan().nanoseconds(), 3000000004LL);
  EXPECT_EQ(qos.liveliness_lease_duration().nanoseconds(), 5000000006LL);
  EXPECT_TRUE(qos.avoid_ros_namespace_conventions());
  EXPECT_EQ(qos.get_rmw_qos_profile(), profile);
  EXPECT_EQ(static_cast<int>(rclcpp::LivelinessPolicy::BestAvailable), 5);
  EXPECT_EQ(static_cast<int>(rclcpp::ReliabilityPolicy::BestAvailable), 4);
  EXPECT_EQ(static_cast<int>(rclcpp::HistoryPolicy::SystemDefault), 0);
}

TEST_F(QoSTest, PolicyNameIsAvailableFromQosHeader) {
  EXPECT_EQ(rclcpp::qos_policy_name_from_kind(RMW_QOS_POLICY_RELIABILITY), "RELIABILITY_QOS_POLICY");
  EXPECT_EQ(rclcpp::qos_policy_name_from_kind(RMW_QOS_POLICY_LIFESPAN), "LIFESPAN_QOS_POLICY");
  EXPECT_EQ(rclcpp::qos_policy_name_from_kind(RMW_QOS_POLICY_INVALID), "INVALID_QOS_POLICY");
}

TEST_F(QoSTest, DdsDurationsRejectNarrowingBeforeEntityCreation) {
  using lwrcl::detail::validate_dds_durations;
  const RMWDuration oversized{int64_t{1} << 32, 0};
  EXPECT_NO_THROW(validate_dds_durations(lwrcl::BestAvailableQoS{}, true));
  EXPECT_NO_THROW(validate_dds_durations(QoS(1).deadline(RMWDuration{INT32_MAX, 999999999}), true));
  EXPECT_THROW(validate_dds_durations(QoS(1).deadline(oversized), false), std::invalid_argument);
  EXPECT_THROW(validate_dds_durations(QoS(1).lifespan(oversized), true), std::invalid_argument);
  EXPECT_NO_THROW(validate_dds_durations(QoS(1).lifespan(oversized), false));
  EXPECT_THROW(validate_dds_durations(QoS(1).liveliness_lease_duration(RMWDuration{-1, 0}), true),
               std::invalid_argument);
  EXPECT_THROW(validate_dds_durations(QoS(1).deadline(RMWDuration{1, 1000000000}), false),
               std::invalid_argument);
}
