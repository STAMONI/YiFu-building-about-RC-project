#include <chrono>
#include <iomanip>
#include <iostream>
#include <set>
#include <sstream>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

int main(int argc, char ** argv)
{
  if (argc != 2) {
    return 2;
  }
  const auto duration = std::chrono::duration<double>(std::stod(argv[1]));
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("indoor_tf_sample");
  std::set<std::string> edges;
  auto subscribe = [&](const std::string & topic, const rclcpp::QoS & qos) {
    return node->create_subscription<tf2_msgs::msg::TFMessage>(
      topic, qos, [&, topic](const tf2_msgs::msg::TFMessage & msg,
      const rclcpp::MessageInfo & info) {
        const auto & gid = info.get_rmw_message_info().publisher_gid;
        for (const auto & transform : msg.transforms) {
          std::ostringstream row;
          row << transform.header.frame_id << '\t' << transform.child_frame_id << '\t'
              << topic << '\t' << std::hex << std::setfill('0');
          for (const auto byte : gid.data) {
            row << std::setw(2) << static_cast<unsigned>(byte);
          }
          edges.insert(row.str());
        }
      });
  };
  auto dynamic_tf = subscribe("/tf", rclcpp::QoS(100).best_effort());
  auto static_tf = subscribe("/tf_static", rclcpp::QoS(100).transient_local());
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  const auto deadline = std::chrono::steady_clock::now() + duration;
  while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
    executor.spin_once(std::chrono::milliseconds(100));
  }
  for (const auto & row : edges) {
    std::cout << row << '\n';
  }
  rclcpp::shutdown();
}
