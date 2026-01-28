// clang-format off
#include <rclcpp/rclcpp.hpp>

#include "ulam_lio_ros.hpp"
// clang-format on

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    
    auto node = std::make_shared<ulam::UlamLIONode>();

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node->get_node_base_interface());
    executor.spin();

    rclcpp::shutdown();
    return 0;
}