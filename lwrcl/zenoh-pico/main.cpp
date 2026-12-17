#include <rclcpp/rclcpp.hpp>
#include "message.hpp"

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    if (!rclcpp::ok()) return 1;
    auto node = std::make_shared<rclcpp::Node>("stm32");
    auto pub = node->create_publisher<Message>("stm32_out", 1);
    auto sub = node->create_subscription<Message>("stm32_in", 1, [pub](const Message &msg) {
        pub->publish(msg);
#ifdef HOST_ONCE
        rclcpp::sleep_for(std::chrono::milliseconds(200));
        rclcpp::shutdown();
#endif
    });
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
