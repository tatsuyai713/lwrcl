#include "ROSTypeImagePubSubMono.hpp"
#include "../../common/image_filters.hpp"
#include <iostream>
#include <chrono>

ROSTypeImagePubSubMono::ROSTypeImagePubSubMono(uint16_t domain_number)
    : Node(domain_number), publish_topic_name_("default_topic"), subscribe_topic_name_("default_topic"), interval_ms_(1000)
{
  counter_ = 0;

  init();
}

ROSTypeImagePubSubMono::ROSTypeImagePubSubMono(const std::string &node_name)
    : Node(node_name), publish_topic_name_("default_topic"), subscribe_topic_name_("default_topic"), interval_ms_(1000)
{
  counter_ = 0;

  init();
}

ROSTypeImagePubSubMono::ROSTypeImagePubSubMono(std::shared_ptr<rclcpp::DomainParticipant> participant)
    : Node(participant), publish_topic_name_("default_topic"), subscribe_topic_name_("default_topic"), interval_ms_(1000)
{
  counter_ = 0;

  init();
}

ROSTypeImagePubSubMono::ROSTypeImagePubSubMono(std::shared_ptr<rclcpp::DomainParticipant> participant, const std::string &node_name)
    : Node(participant, node_name), publish_topic_name_("default_topic"), subscribe_topic_name_("default_topic"), interval_ms_(1000)
{
  counter_ = 0;

  init();
}

ROSTypeImagePubSubMono::~ROSTypeImagePubSubMono()
{
}

void ROSTypeImagePubSubMono::init()
{
  this->declare_parameter("publish_topic_name", std::string("default_topic_pub"));
  this->declare_parameter("publish_topic_interval_ms", 100);
  this->declare_parameter("subscribe_topic_name", std::string("default_topic_sub"));
  this->declare_parameter("subscribe_topic_interval_ms", 100);

  this->get_parameter("publish_topic_name", publish_topic_name_);
  this->get_parameter("publish_topic_interval_ms", interval_ms_);
  this->get_parameter("subscribe_topic_name", subscribe_topic_name_);
  
  std::cout << "publish_topic_name: " << publish_topic_name_ << std::endl;
  std::cout << "interval_ms: " << interval_ms_ << std::endl;
  std::cout << "subscribe_topic_name: " << subscribe_topic_name_ << std::endl;

  if (interval_ms_ <= 0)
  {
    std::cerr << "Interval Time Error!" << std::endl;
    return;
  }

  publisher_ptr_ = create_publisher<sensor_msgs::msg::Image>(publish_topic_name_, 10);
  if (!publisher_ptr_)
  {
    std::cerr << "Error: Failed to create a publisher." << std::endl;
    return;
  }

  subscriber_ptr_ = create_subscription<sensor_msgs::msg::Image>(subscribe_topic_name_, 10, std::bind(&ROSTypeImagePubSubMono::callbackSubscribe, this, std::placeholders::_1));
  if (subscriber_ptr_ == 0)
  {
    std::cerr << "Error: Failed to create a subscription." << std::endl;
    return;
  }

  return;
}

void ROSTypeImagePubSubMono::callbackSubscribe(sensor_msgs::msg::Image::SharedPtr message)
{
  if (message == nullptr)
  {
    std::cerr << "Error: Received null message in callback." << std::endl;
    return;
  }

  auto output = image_example::filter_image(*message, image_example::Filter::Mono);
  if (!output)
  {
    RCLCPP_WARN_ONCE(this->get_logger(), "Skipping invalid or unsupported image (expected bgr8 or rgb8)");
    return;
  }

  publisher_ptr_->publish(output);
}
