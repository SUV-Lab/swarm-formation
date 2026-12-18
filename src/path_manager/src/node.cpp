#include <rclcpp/rclcpp.hpp>
#include "path_manager/replan_fsm.h"
#include <rclcpp/executors.hpp>
#include <optional>
#include <stdexcept>

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("path_manager");

    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions{});
    std::optional<path_manager::ReplanFSM> fsm;
    try {
        fsm.emplace(node);
    } catch (const std::invalid_argument &error) {
        RCLCPP_ERROR(node->get_logger(), "Invalid planner configuration: %s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    // The FSM idles until a /mission/trajectory_command arrives (startMissionPlan).
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}
