"""
piper_gazebo/launch/piper_with_gripper/piper_pick_and_place.launch.py
====================================================================

【文件概述】
完整的抓取演示启动文件 — 包含：
  1. Gazebo 仿真环境（带目标物体的世界文件）
  2. robot_state_publisher（TF 树）
  3. 机器人模型生成 + ros2_control 控制器加载
  4. MoveIt2 move_group（运动规划）
  5. RViz2 + MoveIt 插件（可视化）
  6. pick_and_place 节点（自动抓取码放）

启动后自动执行抓取：
  绿色圆柱(green_cylinder) → 红色方块(red_box) → 蓝色圆柱(blue_sphere)

【piper_pick.world 的特殊之处】
  该世界文件包含：
  - 三个抓取目标物体
  - LinkAttacherPlugin 配置（提供 /piper/attach /piper/detach 服务）
  - 地面和光照预设

【与 piper_gazebo_moveit.launch.py 的区别】
  - 加载了带物体的 world 文件而非空世界
  - 设置 GAZEBO_PLUGIN_PATH 使插件可被 Gazebo 加载
  - 使用 controller_manager/spawner 加载控制器（更稳定）
  - moveit_manage_controllers=True（MoveIt 接管控制器管理）
  - 额外启动 pick_and_place 执行节点

【用法】
  ros2 launch piper_gazebo piper_pick_and_place.launch.py
"""

import os

from launch import LaunchDescription
from launch.actions import ExecuteProcess, RegisterEventHandler, SetEnvironmentVariable
from launch_ros.actions import SetParameter
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

import xacro
import re

from ament_index_python.packages import get_package_prefix

from moveit_configs_utils import MoveItConfigsBuilder


def remove_comments(text: str) -> str:
    """去除 URDF/XML 字符串中的注释 <!-- ... -->"""
    return re.sub(r"<!--(.*?)-->", "", text, flags=re.DOTALL)


def generate_launch_description() -> LaunchDescription:
    # ── 全局参数 ──────────────────────────────────────────────────────────
    # 使用 Gazebo 仿真时间，而非系统时钟
    set_sim_time = SetParameter(name="use_sim_time", value=True)

    # ── 环境变量 ──────────────────────────────────────────────────────────
    # 为了让 Gazebo 能够加载 link_attacher 插件，必须设置：
    #   GAZEBO_PLUGIN_PATH → 包含编译好的 liblink_attacher_plugin.so
    #   LD_LIBRARY_PATH    → 包含 ROS2 typesupport 库（插件 dlopen 时的依赖）
    pkg_prefix = get_package_prefix("piper_gazebo")
    plugin_lib = os.path.join(pkg_prefix, "lib", "piper_gazebo")
    typesupport_lib = os.path.join(pkg_prefix, "lib")

    gazebo_plugin_path = SetEnvironmentVariable(
        "GAZEBO_PLUGIN_PATH",
        f"{plugin_lib}:{os.environ.get('GAZEBO_PLUGIN_PATH', '')}",
    )
    gazebo_lib_path = SetEnvironmentVariable(
        "LD_LIBRARY_PATH",
        f"{typesupport_lib}:{os.environ.get('LD_LIBRARY_PATH', '')}",
    )

    # ── 1. 编译 Gazebo URDF ──────────────────────────────────────────────
    pkg_desc_share = FindPackageShare("piper_description").find("piper_description")
    urdf_path = os.path.join(pkg_desc_share, "urdf/piper_description_gazebo.xacro")
    doc = xacro.parse(open(urdf_path))
    xacro.process_doc(doc)
    robot_description = {"robot_description": remove_comments(doc.toxml())}

    # ── 2. World 文件路径（含抓取物体） ────────────────────────────────────
    # piper_pick.world 包含：
    #   三个长方体/圆柱体物体
    #   LinkAttacherPlugin 的 SDF 配置
    world_path = os.path.join(
        FindPackageShare("piper_gazebo").find("piper_gazebo"),
        "worlds/piper_pick.world",
    )

    # ── 3. 启动 Gazebo 服务器（加载带物体的世界） ────────────────────────────
    # 与空世界启动的区别：cmd 中包含 world_path 参数
    start_gazebo = ExecuteProcess(
        cmd=[
            "gazebo",
            "--verbose",
            world_path,
            "-s", "libgazebo_ros_init.so",
            "-s", "libgazebo_ros_factory.so",
        ],
        output="screen",
    )

    # ── 4. robot_state_publisher ─────────────────────────────────────────
    # 发布 /robot_description + TF 树（base_link → ... → link6 → gripper）
    node_rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[robot_description, {"publish_frequency": 15.0}],
        output="screen",
    )

    # ── 5. 在 Gazebo 中生成机器人 ────────────────────────────────────────
    spawn_entity = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=["-entity", "piper", "-topic", "robot_description"],
        output="screen",
    )

    # ── 6. 加载控制器（使用 controller_manager/spawner） ──────────────────
    # 此处使用 spawner 替代 ExecuteProcess("ros2 control load_controller")，
    # 因为 spawner 启动更可靠，会等待 controller_manager 就绪
    load_joint_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster",
                   "--controller-manager", "/controller_manager"],
        output="screen",
    )
    load_arm_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["arm_controller",
                   "--controller-manager", "/controller_manager"],
        output="screen",
    )
    load_gripper_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["gripper_controller",
                   "--controller-manager", "/controller_manager"],
        output="screen",
    )

    # 事件链：spawn → broadcaster → [arm, gripper]
    on_spawn = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_entity,
            on_exit=[load_joint_broadcaster],
        )
    )
    on_broadcaster = RegisterEventHandler(
        OnProcessExit(
            target_action=load_joint_broadcaster,
            on_exit=[load_arm_controller, load_gripper_controller],
        )
    )

    # ── 7. MoveIt2 配置 ─────────────────────────────────────────────────
    # 从 piper_moveit 包中读取所有 MoveIt 配置
    moveit_config = MoveItConfigsBuilder("piper", package_name="piper_moveit").to_moveit_configs()

    # ── 8. move_group（运动规划核心） ────────────────────────────────────
    # moveit_manage_controllers=True：
    #   让 MoveIt 自动通过 controller_manager 发现和管理控制器，
    #   而不是由 launch 文件在外部管理
    move_group_params = {
        "publish_robot_description_semantic": True,
        "allow_trajectory_execution": True,
        "moveit_manage_controllers": True,
        "capabilities": moveit_config.move_group_capabilities["capabilities"],
        "disable_capabilities": moveit_config.move_group_capabilities["disable_capabilities"],
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
        "monitor_dynamics": False,
    }

    node_move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict(), move_group_params],
    )

    # ── 9. RViz ─────────────────────────────────────────────────────────
    rviz_config = str(moveit_config.package_path / "config/moveit.rviz")

    node_rviz = Node(
        package="rviz2",
        executable="rviz2",
        output="log",
        arguments=["-d", rviz_config],
        parameters=[
            moveit_config.planning_pipelines,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
        ],
    )

    # ── 10. pick-and-place 节点（延时启动） ──────────────────────────────
    # pick_and_place 可执行程序内部会等待 move_group 就绪才执行，
    # 因此这里不需要显式延时或事件处理器
    node_pick = Node(
        package="piper_gazebo",
        executable="pick_and_place",
        output="screen",
        parameters=[moveit_config.robot_description, moveit_config.robot_description_semantic],
    )

    # ── 组装 LaunchDescription ──────────────────────────────────────────
    ld = LaunchDescription()

    # 全局参数
    ld.add_action(set_sim_time)

    # 环境变量（必须在 Gazebo 启动前设置）
    ld.add_action(gazebo_plugin_path)
    ld.add_action(gazebo_lib_path)

    # Gazebo + 机器人
    ld.add_action(start_gazebo)
    ld.add_action(node_rsp)
    ld.add_action(spawn_entity)
    ld.add_action(on_spawn)
    ld.add_action(on_broadcaster)

    # MoveIt + RViz + 自动抓取
    ld.add_action(node_move_group)
    ld.add_action(node_rviz)
    ld.add_action(node_pick)

    return ld
