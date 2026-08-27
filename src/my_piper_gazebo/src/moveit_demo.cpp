#include <chrono>
#include <memory>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit_msgs/msg/robot_trajectory.hpp>

using moveit::planning_interface::MoveGroupInterface;

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<rclcpp::Node>(
        "moveit_demo",
        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)
    );

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);

    std::thread spinner([&executor]() {
        executor.spin();
    });

    MoveGroupInterface move_group(node, "arm");

    move_group.setPlanningTime(10.0);
    move_group.setNumPlanningAttempts(5);
    move_group.setMaxVelocityScalingFactor(0.2);
    move_group.setMaxAccelerationScalingFactor(0.2);
    //关节规划
    // std::vector<double> target_joint_position = {0.2, 0.4, -0.4, 0.1, 0.2, 0.0};

    // move_group.setJointValueTarget(target_joint_position);

    //笛卡尔规划
    //move_group.setStartStateToCurrentState();

    // geometry_msgs::msg::Pose current_pose = move_group.getCurrentPose().pose;
    // RCLCPP_INFO(node->get_logger(), "Current pose: x=%.3f, y=%.3f z=%.3f", 
    //                                 current_pose.position.x, current_pose.position.y, current_pose.position.z);

    // geometry_msgs::msg::Pose target_pose = current_pose;
    // target_pose.position.z += 0.15;

    // std::vector<geometry_msgs::msg::Pose> waypoints;
    // waypoints.push_back(target_pose);

    // moveit_msgs::msg::RobotTrajectory trajectory;

    // const double eef_step = 0.005;
    // const double jump_threshold = 0.0;
    // const bool avoid_collisions = true;

    // double fraction = move_group.computeCartesianPath(
    //     waypoints,
    //     eef_step,
    //     jump_threshold,
    //     trajectory,
    //     avoid_collisions
    // );
    // RCLCPP_INFO(node -> get_logger(),
    // "Cartesian path: %.2f%%",
    // fraction * 100.0
    // );

    // if(fraction < 0.90){
    //     RCLCPP_ERROR(node -> get_logger(),
    //     "Cartesian planning failed: only %.2f%% completed", fraction * 100.0);

    //     executor.cancel();
    //     spinner.join();

    //     rclcpp::shutdown();
    //     return 1;
    // }

    //ompl规划
    geometry_msgs::msg::Pose target_pose;

    target_pose = move_group.getCurrentPose().pose;

    target_pose.position.z += 0.20;

    move_group.setPoseTarget(target_pose);

    MoveGroupInterface::Plan plan;
    auto plan_result = move_group.plan(plan);

    if(plan_result == moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_INFO(node->get_logger(), "Planning succeeded");

        auto execute_result = move_group.execute(plan);

        if(execute_result == moveit::core::MoveItErrorCode::SUCCESS) {
            RCLCPP_INFO(node->get_logger(), "Execution succeeded");
        }else{
            RCLCPP_ERROR(node->get_logger(), "Execution failed");
        }
    }else{
         RCLCPP_ERROR(node->get_logger(), "Planning failed");
     }

    executor.cancel();
    spinner.join();

    rclcpp::shutdown();
    return 0;
}
