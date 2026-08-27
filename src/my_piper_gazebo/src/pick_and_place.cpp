#include <chrono>
#include <memory>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>

#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit_msgs/msg/robot_trajectory.hpp>

using moveit::planning_interface::MoveGroupInterface;
using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    auto grasp_node = std::make_shared<rclcpp::Node>("gripper_demo");

    auto grasp_client = rclcpp_action::create_client<FollowJointTrajectory>(
        grasp_node, "/gripper_controller/follow_joint_trajectory"); 

    if(!grasp_client->wait_for_action_server(std::chrono::seconds(5))){
        RCLCPP_ERROR(grasp_node->get_logger(), "gripper action server not available");
        rclcpp::shutdown();
        return 1;
    }


    auto node = std::make_shared<rclcpp::Node>(
        "pick_and_place",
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

    
    FollowJointTrajectory::Goal goal;
    goal.trajectory.joint_names = {"joint7", "joint8"};

    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = {0.035, -0.035};
    point.time_from_start.sec = 1;

    goal.trajectory.points.push_back(point);

    auto goal_future = grasp_client->async_send_goal(goal);
    if(rclcpp::spin_until_future_complete(
        grasp_node, goal_future) != rclcpp::FutureReturnCode::SUCCESS){
        RCLCPP_ERROR(grasp_node->get_logger(), "Failed to send goal");
        rclcpp::shutdown();
        return 1;
    }

    auto goal_handle = goal_future.get();

    if(!goal_handle) {
        RCLCPP_ERROR(grasp_node->get_logger(), "Goal rejected");
        rclcpp::shutdown();
        return 1;
    }

    auto result_future = grasp_client->async_get_result(goal_handle);
    rclcpp::spin_until_future_complete(grasp_node, result_future);
    RCLCPP_INFO(grasp_node->get_logger(), "grasp open succeed!!");
    //首先打开夹爪，前往规划地点上5cm -> 下降8cm -> 上升10cm
     /*
     圆柱半径0.012m , 高度0.10m
     坐标：
    red 0.40 -0.18 0.05
    green 0.40 0.18 0.05
    blue 0.40 0.18 0.05
     */
    geometry_msgs::msg::Pose target_pose;
    geometry_msgs::msg::Pose red_position;
    geometry_msgs::msg::Pose green_position;
    geometry_msgs::msg::Pose blue_position;

    red_position = move_group.getCurrentPose().pose;
    green_position = move_group.getCurrentPose().pose;
    blue_position = move_group.getCurrentPose().pose;
    target_pose = move_group.getCurrentPose().pose;

    // target_pose.position.x = 0.40 - 0.1358;
    // target_pose.position.y = -0.18;
    // target_pose.position.z = 0.20;
    target_pose.position.x = red_position.position.x - 0.1358;
    target_pose.position.y = red_position.position.y;
    target_pose.position.z = red_position.position.z + 0.35;

    std::vector<geometry_msgs::msg::Pose> waypoints;
    waypoints.push_back(target_pose);

    moveit_msgs::msg::RobotTrajectory trajectory;

    const double eef_step = 0.005;
    const double jump_threshold = 0.0;
    const bool avoid_collisions = true;

    double fraction = move_group.computeCartesianPath(
        waypoints,
        eef_step,
        jump_threshold,
        trajectory,
        avoid_collisions
    );
    RCLCPP_INFO(node -> get_logger(),
    "Cartesian path: %.2f%%",
    fraction * 100.0
    );

    if(fraction < 0.90){
        RCLCPP_ERROR(node -> get_logger(),
        "Cartesian planning failed: only %.2f%% completed", fraction * 100.0);
        executor.cancel();
        spinner.join();
        rclcpp::shutdown();
        return 1;
    }

    move_group.setPoseTarget(target_pose);

    MoveGroupInterface::Plan plan;
    auto plan_result = move_group.plan(plan);

    if(plan_result == moveit::core::MoveItErrorCode::SUCCESS){
        RCLCPP_INFO(node->get_logger(), "Planning Successed");

        auto execute_result = move_group.execute(plan);
        if(execute_result == moveit::core::MoveItErrorCode::SUCCESS){
            RCLCPP_INFO(node->get_logger(), "Executing Successed");
        }else{
            RCLCPP_ERROR(node->get_logger(), "Executing Failed");
        }
    }else{
        RCLCPP_ERROR(node->get_logger(), "planning Failed");
    }

    std::this_thread::sleep_for(std::chrono::seconds(2));
    RCLCPP_INFO(node->get_logger(), "Start second plan");


    target_pose.position.z -= 0.15;

    move_group.setPoseTarget(target_pose);
    plan_result = move_group.plan(plan);
    if(plan_result == moveit::core::MoveItErrorCode::SUCCESS){
        RCLCPP_INFO(node->get_logger(), "The Plan_2 Successed");

        auto execute_result = move_group.execute(plan);
        if(execute_result == moveit::core::MoveItErrorCode::SUCCESS){
            RCLCPP_INFO(node->get_logger(), "The Plan_2 Execute Successed");
        }else{
            RCLCPP_ERROR(node->get_logger(), "The Plan_2 Execute Failed");
        }
    }else{
        RCLCPP_ERROR(node->get_logger(), "The Plan_2 Planning Failed");
    }

    executor.cancel();
    spinner.join();

    rclcpp::shutdown();
    return 0;
}
