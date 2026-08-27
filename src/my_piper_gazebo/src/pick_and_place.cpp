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
#include  <my_piper_gazebo/srv/attach.hpp>

using Attach = my_piper_gazebo::srv::Attach;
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

    auto attach_client = grasp_node->create_client<Attach>("/link_attacher/attach");
    if(!attach_client->wait_for_service(std::chrono::seconds(3))){
        RCLCPP_ERROR(grasp_node->get_logger(), "Attach service unavaliable");
        return 1;
    }

     auto detach_client = grasp_node->create_client<Attach>("/link_attacher/detach");
    if(!detach_client->wait_for_service(std::chrono::seconds(3))){
        RCLCPP_ERROR(grasp_node->get_logger(), "Detach service unavaliable");
        return 1;
    }


    auto request = std::make_shared<Attach::Request>();
    request -> parent_model = "piper";
    request -> parent_link = "link6";
    request -> child_model = "red";
    request -> child_link = "link";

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
    double tcp_length = 0.1358;
    //首先打开夹爪，前往规划地点上5cm -> 下降8cm -> 上升10cm
     /*
     圆柱半径0.012m , 高度0.10m
     坐标：
    red 0.55 -0.18 0.05
     */
    geometry_msgs::msg::Pose target_pose;
    geometry_msgs::msg::Pose red_position;
    geometry_msgs::msg::Pose origin_pose;

    red_position.position.x = 0.55;
    red_position.position.y = -0.18;
    red_position.position.z = 0.05;

    target_pose = move_group.getCurrentPose().pose;
    origin_pose = move_group.getCurrentPose().pose;

 
    target_pose.position.x = red_position.position.x - tcp_length;
    target_pose.position.y = red_position.position.y;
    target_pose.position.z = red_position.position.z + 0.05;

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

    auto future = attach_client -> async_send_request(request);

    if(rclcpp::spin_until_future_complete(grasp_node, future) == rclcpp::FutureReturnCode::SUCCESS){
        auto response = future.get();
        RCLCPP_INFO(grasp_node->get_logger(), "Attach succeed");
    }


    std::this_thread::sleep_for(std::chrono::seconds(2));
    RCLCPP_INFO(node->get_logger(), "Start 2th plan");


    target_pose.position.z += 0.15;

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

    std::this_thread::sleep_for(std::chrono::seconds(2));
    RCLCPP_INFO(node->get_logger(), "Start 3th plan");


    target_pose.position.y += 0.30;

    move_group.setPoseTarget(target_pose);
    plan_result = move_group.plan(plan);
    if(plan_result == moveit::core::MoveItErrorCode::SUCCESS){
        RCLCPP_INFO(node->get_logger(), "The Plan_3 Successed");

        auto execute_result = move_group.execute(plan);
        if(execute_result == moveit::core::MoveItErrorCode::SUCCESS){
            RCLCPP_INFO(node->get_logger(), "The Plan_3 Execute Successed");
        }else{
            RCLCPP_ERROR(node->get_logger(), "The Plan_3 Execute Failed");
        }
    }else{
        RCLCPP_ERROR(node->get_logger(), "The Plan_3 Planning Failed");
    }

     future = detach_client -> async_send_request(request);

    if(rclcpp::spin_until_future_complete(grasp_node, future) == rclcpp::FutureReturnCode::SUCCESS){
        auto response = future.get();
        RCLCPP_INFO(grasp_node->get_logger(), "Attach succeed");
    }

    std::this_thread::sleep_for(std::chrono::seconds(2));
    RCLCPP_INFO(node->get_logger(), "Start 4th plan");


    move_group.setPoseTarget(origin_pose);
    plan_result = move_group.plan(plan);
    if(plan_result == moveit::core::MoveItErrorCode::SUCCESS){
        RCLCPP_INFO(node->get_logger(), "The Plan_4 Successed");

        auto execute_result = move_group.execute(plan);
        if(execute_result == moveit::core::MoveItErrorCode::SUCCESS){
            RCLCPP_INFO(node->get_logger(), "The Plan_4 Execute Successed");
        }else{
            RCLCPP_ERROR(node->get_logger(), "The Plan_4 Execute Failed");
        }
    }else{
        RCLCPP_ERROR(node->get_logger(), "The Plan_4 Planning Failed");
    }



    executor.cancel();
    spinner.join();

    rclcpp::shutdown();
    return 0;
}
