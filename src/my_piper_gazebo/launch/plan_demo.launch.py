from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    moveit_demo = Node(
        package="my_piper_gazebo",
        executable="moveit_demo",
        name="moveit_demo",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    return LaunchDescription([
        moveit_demo
    ])