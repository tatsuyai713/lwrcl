#include <gtest/gtest.h>
#include <algorithm>
#include <sys/wait.h>
#include <unistd.h>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

// Fork before initializing either middleware. The observer creates no endpoints
// and neither node spins: discovery must work independently of message delivery.
TEST(GraphDiscovery, SeparateProcessesAndDomains)
{
  int ready[2], stop[2];
  ASSERT_EQ(pipe(ready), 0);
  ASSERT_EQ(pipe(stop), 0);
  const auto suffix = std::to_string(getpid());
  const auto name = "peer_" + suffix;
  const auto topic = "/graph/topic_" + suffix;
  using Message = std_msgs::msg::String;
  const auto pid = fork();
  ASSERT_GE(pid, 0);
  if (pid == 0)
  {
    close(ready[0]);
    close(stop[1]);
    rclcpp::init(0, nullptr);
    auto peer = std::make_shared<rclcpp::Node>(57, name, "/graph");
    auto pub = peer->create_publisher<Message>(topic, 10);
    auto sub = peer->create_subscription<Message>(topic, 10, [](std::shared_ptr<Message>) {});
    char byte = 1;
    if (write(ready[1], &byte, 1) != 1 || read(stop[0], &byte, 1) != 1) _exit(1);
    _exit(0);  // Bypass destructors to simulate an abrupt exit.
  }
  close(ready[1]);
  close(stop[0]);
  char byte = 0;
  ASSERT_EQ(read(ready[0], &byte, 1), 1);
  close(ready[0]);
  rclcpp::init(0, nullptr);
  {
    auto observer = std::make_shared<rclcpp::Node>(57, "observer_" + suffix);
    auto contains = [](const auto &node, const std::string &fqn) {
      auto names = node->get_node_names();
      return std::find(names.begin(), names.end(), fqn) != names.end();
    };
    EXPECT_TRUE(contains(observer, "/observer_" + suffix));
    EXPECT_TRUE(contains(observer, "/graph/" + name));
    EXPECT_EQ(observer->count_publishers(topic), 1u);
    EXPECT_EQ(observer->count_subscribers(topic), 1u);
    EXPECT_EQ(observer->get_topic_names_and_types()[topic], std::vector<std::string>{"std_msgs/msg/String"});
    auto other = std::make_shared<rclcpp::Node>(58, "other_" + suffix);
    EXPECT_FALSE(contains(other, "/graph/" + name));
    EXPECT_FALSE(contains(other, "/observer_" + suffix));
    EXPECT_EQ(other->count_publishers(topic), 0u);

    EXPECT_EQ(write(stop[1], &byte, 1), 1);
    close(stop[1]);
    int status = 0;
    EXPECT_EQ(waitpid(pid, &status, 0), pid);
    EXPECT_EQ(status, 0);
    EXPECT_FALSE(contains(observer, "/graph/" + name));
    EXPECT_EQ(observer->count_publishers(topic), 0u);
    EXPECT_EQ(observer->get_topic_names_and_types().count(topic), 0u);
  }
  rclcpp::shutdown();
}
