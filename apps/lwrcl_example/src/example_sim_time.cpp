// A node whose timers follow simulation time.
//
//   example_sim_clock_pub 10 &
//   example_sim_time --ros-args -p use_sim_time:=true
//
// With use_sim_time the 1 s timer below runs on /clock: it fires ten times per
// wall-clock second when the clock publisher runs at 10x, and stops when the
// simulation is paused. Without use_sim_time it fires once per second.
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

class SimTimeNode : public rclcpp::Node
{
public:
  SimTimeNode() : Node("sim_time_example")
  {
    bool use_sim_time = false;
    get_parameter("use_sim_time", use_sim_time);
    RCLCPP_INFO(get_logger(), "use_sim_time: %s", use_sim_time ? "true" : "false");

    // create_timer() uses the node clock (ROS time); create_wall_timer() would
    // keep running on the steady clock.
    timer_ = create_timer(1s, [this]() {
      const auto now = this->now();
      RCLCPP_INFO(get_logger(), "tick: now = %.3f s", now.seconds());
    });
  }

private:
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SimTimeNode>());
  rclcpp::shutdown();
  return 0;
}
