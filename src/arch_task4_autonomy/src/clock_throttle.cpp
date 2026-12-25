// /clock comes at 1 kHz, one message per physics step. Taking it in costs a Python node about half a
// CPU core, so the Python nodes of this package use this 100 Hz copy instead.
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

int main(int argc, char ** argv)
{
  using rosgraph_msgs::msg::Clock;
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("clock_throttle");
  auto pub = node->create_publisher<Clock>("/clock_100hz", rclcpp::ClockQoS());
  int64_t last = -1;
  auto sub = node->create_subscription<Clock>("/clock", rclcpp::ClockQoS(), [&](Clock::ConstSharedPtr m) {
      const int64_t slot = rclcpp::Time(m->clock).nanoseconds() / 10000000;
      if (slot != last) {
        last = slot;
        pub->publish(*m);
      }
    });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
