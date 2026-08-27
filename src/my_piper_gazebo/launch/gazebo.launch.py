import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription

from launch.actions import IncludeLaunchDescription
from launch.event_handlers import OnProcessExit
from launch.actions import RegisterEventHandler
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node

def generate_launch_description():
    description_package = get_package_share_directory(
        'my_piper_description'
    )

    gazebo_package = get_package_share_directory(
        'gazebo_ros'
    )

    moveit_package = get_package_share_directory(
        'my_piper_moveit'
    )

    my_piper_gazebo_package = get_package_share_directory(
        "my_piper_gazebo"
    )
    world_file = os.path.join(
        my_piper_gazebo_package, "worlds", "pick_and_place.world",
    )

    urdf_file = os.path.join(description_package, 'urdf', 'my_piper_description_gazebo.urdf')

    with open(urdf_file, 'r') as file:
        robot_description_content = file.read()

    robot_description = {
        'robot_description': robot_description_content
    }

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            robot_description,
            {'use_sim_time': True}
        ]
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_package, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            "world": world_file,
            "verbose": "true",
        }.items(),
    )

    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'piper',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.0'
        ]
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        name='spawn_joint_state_broadcaster',
        output='screen',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager',
            '/controller_manager'
        ]
    )

    arm_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        name='spawn_arm_controller',
        output='screen',
        arguments=[
            'arm_controller',
            '--controller-manager',
            '/controller_manager'
        ]
    )

    gripper_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        name='spawn_gripper_controller',
        output='screen',
        arguments=[
            'gripper_controller',
            '--controller-manager',
            '/controller_manager'
        ]
    )

    load_controllers_after_spawn = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=[
                joint_state_broadcaster_spawner,
                arm_controller_spawner,
                gripper_controller_spawner
            ]
        )
    )

    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(moveit_package, 'launch', 'move_group.launch.py') 
        ),
        launch_arguments={'use_sim_time': 'true'}.items()
    )

    moveit_rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(moveit_package, 'launch', 'moveit_rviz.launch.py')
        ),
        launch_arguments={'use_sim_time': 'true'}.items()
    )


    return LaunchDescription([
        gazebo,
        robot_state_publisher,
        spawn_robot,
        load_controllers_after_spawn,
        move_group,
        moveit_rviz
    ])


