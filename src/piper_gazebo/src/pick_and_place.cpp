/**
 * ============================================================================
 *  piper_gazebo/src/pick_and_place.cpp
 *
 *  【文件概述】
 *  Piper 六轴机械臂的自动抓取（Pick-and-Place）主程序。
 *  通过 MoveIt2 的规划接口和 Gazebo 仿真中的物体吸附服务，
 *  实现对多种形状物体的全自动流水线式抓取与码放。
 *
 *  【执行的数据流】
 *  1. main() 启动 PickNode（ROS2 节点），等待运行时依赖就绪
 *  2. 连接到 MoveIt2 MoveGroupInterface — 运动规划 / 执行
 *  3. 机械臂回到 home 关节姿态
 *  4. 对每个目标物体（绿色圆柱 → 红色方块 → 蓝色圆柱）：
 *     a. 从 Gazebo 实时读取物体当前位置（可能被碰撞推移）
 *     b. 计算完整 8 步骤位姿序列：approach → descent → attach → lift
 *        → transfer → release → detach → retract
 *     c. 优先使用笛卡尔直线规划（computeCartesianPath），
 *        失败时降级为普通关节空间规划
 *     d. 抓取成功则记录，全部放完后回到零位
 *  5. 关机 — 返回码 0=全部成功, 1=部分失败, 2/3=启动失败
 *
 *  【关键依赖】
 *    - /gripper_controller/follow_joint_trajectory (Action) — 夹爪控制
 *    - /get_entity_state (Service) — Gazebo 物体位置读取
 *    - /piper/attach / /piper/detach (Service) — 物体吸附/分离
 *    - /move_action (Action) — MoveIt2 move_group 运动规划
 * ============================================================================
 */

#include <algorithm>
#include <chrono>
#include <future>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <gazebo_msgs/srv/get_entity_state.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/quaternion.hpp>

#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit_msgs/action/move_group.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "piper_gazebo/srv/attach_detach.hpp"

using namespace std::chrono_literals;

// ============================================================================
//  匿名命名空间：局部常量和数据结构（翻译单元内可见）
// ============================================================================
namespace {

/// 节点名称 — 用作 rclcpp 节点标识
constexpr const char *kNodeName = "piper_gazebo_pick_and_place";

/// MoveIt 规划组名称 — 对应 piper.srdf 中定义的 "arm" 组
constexpr const char *kMoveGroupName = "arm";

/// 末端执行器 Link 名称 — 抓取时以该 Link 为运动控制基准
constexpr const char *kEndEffectorLink = "link6";

/// 吸附服务请求中的机器人模型名称
constexpr const char *kAttachRobotModel = "piper";

/// 吸附服务请求中的物体 Link 名称（物体 Gazebo 模型通常只有一个 link）
constexpr const char *kObjectLink = "link";

/// 笛卡尔路径规划的插值步长（米）— 步长越小路径越精细
constexpr double kCartesianStep = 0.005;

/// 笛卡尔路径规划的最低接受比例 — 90% 以上路径被规划成功才执行
constexpr double kCartesianMinFraction = 0.9;

/// 最后一个物体码放时的额外 Z 偏移（防止堆叠时碰撞已放置的物体）
constexpr double kLastObjectHeightOffset = 0.04;

// ---------------------------------------------------------------------------
//  数据结构
// ---------------------------------------------------------------------------

/**
 * Object — 待抓取物体的描述
 *
 *  @param name     物体的 Gazebo 模型名称（需与 world 文件中一致）
 *  @param shape    形状描述（"cylinder" / "box"，仅用于日志输出）
 *  @param x, y, z  物体初始位置（世界坐标系，运行时从 Gazebo 实时读取更新）
 *  @param place_x, place_y  码放目标位置（X-Y 平面）
 */
struct Object {
  std::string name;
  std::string shape;
  double x;
  double y;
  double z;
  double place_x;
  double place_y;
};

/**
 * Vec3 — 三维向量，辅助四元数旋转计算
 */
struct Vec3 {
  double x;
  double y;
  double z;
};

/**
 * ObjectPoses — 抓取一个物体的完整 6 步末端姿态
 *
 *  6 个姿态覆盖从 approach 到 retract 的整个轨迹，每个姿态以
 *  link6（末端执行器根 Link）为参考系。
 *
 *  ┌──────────┬──────────────────────────────────────────┐
 *  │ 字段      │ 含义                                     │
 *  ├──────────┼──────────────────────────────────────────┤
 *  │ approach │ 从上方接近物体（approach_clearance 高度）   │
 *  │ grasp    │ 下降至抓取高度                              │
 *  │ lift     │ 抓取后抬升到安全高度                        │
 *  │ transfer │ 水平移动到码放位置上方                      │
 *  │ release  │ 下移至释放高度，准备放物体                   │
 *  │ retract  │ 放完后抬升离开                             │
 *  └──────────┴──────────────────────────────────────────┘
 */
struct ObjectPoses {
  geometry_msgs::msg::Pose approach;
  geometry_msgs::msg::Pose grasp;
  geometry_msgs::msg::Pose lift;
  geometry_msgs::msg::Pose transfer;
  geometry_msgs::msg::Pose release;
  geometry_msgs::msg::Pose retract;
};

// ---------------------------------------------------------------------------
//  辅助函数
// ---------------------------------------------------------------------------

/**
 * objects() — 定义待抓取物体列表
 *
 *  这些初始坐标与 worlds/piper_pick.world 中的 <pose> 元素一一对应。
 *  每个物体的实际位置会在运行时通过 /get_entity_state 动态更新，
 *  以应对碰撞移动。
 */
std::vector<Object> objects() {
  return {
      {"green_cylinder", "cylinder", 0.45, 0.02, 0.03, 0.300, -0.350},
      {"red_box", "box", 0.36, -0.16, 0.03, 0.300, -0.350},
      {"blue_sphere", "cylinder", 0.55, 0.17, 0.03, 0.300, -0.350},
  };
}

/**
 * rotate() — 用四元数旋转一个三维向量
 *
 *  公式来自四元数旋转的向量形式：
 *    v' = v + 2 * w * (u × v) + 2 * (u × (u × v))
 *  其中 q = (w, u) = (w, x, y, z)
 *
 *  @param q  单位四元数
 *  @param v  待旋转向量
 *  @return   旋转后的向量
 */
Vec3 rotate(const geometry_msgs::msg::Quaternion &q, const Vec3 &v) {
  const Vec3 u{q.x, q.y, q.z};
  const double s = q.w;
  const Vec3 uv{
      u.y * v.z - u.z * v.y,
      u.z * v.x - u.x * v.z,
      u.x * v.y - u.y * v.x,
  };
  const Vec3 uuv{
      u.y * uv.z - u.z * uv.y,
      u.z * uv.x - u.x * uv.z,
      u.x * uv.y - u.y * uv.x,
  };
  return {
      v.x + 2.0 * (s * uv.x + uuv.x),
      v.y + 2.0 * (s * uv.y + uuv.y),
      v.z + 2.0 * (s * uv.z + uuv.z),
  };
}

/**
 * linkPoseForToolPoint() — 根据目标 TCP 位姿反算 link6 位姿
 *
 *  Piper 的夹爪坐标系（TCP）相对于 link6 有固定的 Z 向偏移（tool_z_offset）。
 *  当我们在 TCP 层面规划时（即要让 TCP 到达某点），需要反向补偿该偏移，
 *  得到 link6 的目标位姿。补偿方向需要考虑当前的 TCP 朝向（四元数）。
 *
 *  计算过程：
 *    1. 将 tool_z_offset 沿 TCP 方向旋转到世界坐标系
 *    2. 从 TCP 目标位置减去该偏移 → 得到 link6 位置
 *    3. 姿态保持与 TCP 相同
 *
 *  @param tool_x, tool_y, tool_z  TCP 目标位置（世界坐标系）
 *  @param orientation             TCP 目标姿态（四元数）
 *  @param tool_z_offset           TCP 相对于 link6 的 Z 向偏移量
 *  @return link6 的目标位姿
 */
geometry_msgs::msg::Pose linkPoseForToolPoint(
    double tool_x, double tool_y, double tool_z,
    const geometry_msgs::msg::Quaternion &orientation,
    double tool_z_offset) {
  const Vec3 world_offset = rotate(orientation, {0.0, 0.0, tool_z_offset});

  geometry_msgs::msg::Pose target;
  target.position.x = tool_x - world_offset.x;
  target.position.y = tool_y - world_offset.y;
  target.position.z = tool_z - world_offset.z;
  target.orientation = orientation;
  return target;
}

/**
 * makeObjectPoses() — 根据物体位置和参数生成完整的 6 步位姿序列
 *
 *  将物体世界坐标、安全抬升高度、夹爪偏移等参数，
 *  转换成 moveit 可执行的 link6 位姿。
 *  is_last 参数控制最后一个物体额外的码放 Z 偏移（防止堆叠碰撞）。
 *
 *  @param object            目标物体
 *  @param orientation       TCP 姿态（保持恒定）
 *  @param approach_clearance  接近时高于物体的安全间隙
 *  @param lift_z            抓取后的抬升高度
 *  @param grasp_z_offset    抓取时相对于物体底部的 Z 偏移
 *  @param min_grasp_z       最低抓取高度限制
 *  @param release_z         释放高度
 *  @param tool_z_offset     TCP 相对于 link6 的 Z 偏移
 *  @param is_last           是否为最后一个物体（增加堆叠偏移）
 */
ObjectPoses makeObjectPoses(const Object &object,
                            const geometry_msgs::msg::Quaternion &orientation,
                            double approach_clearance, double lift_z,
                            double grasp_z_offset, double min_grasp_z,
                            double release_z, double tool_z_offset,
                            bool is_last) {
  const double release_target_z =
      release_z + (is_last ? kLastObjectHeightOffset : 0.0);
  const double retract_target_z =
      lift_z + (is_last ? kLastObjectHeightOffset : 0.0);
  const double grasp_z = std::max(object.z + grasp_z_offset, min_grasp_z);
  const double approach_z = std::max(lift_z, object.z + approach_clearance);

  return {
      linkPoseForToolPoint(object.x, object.y, approach_z, orientation,
                           tool_z_offset),
      linkPoseForToolPoint(object.x, object.y, grasp_z, orientation,
                           tool_z_offset),
      linkPoseForToolPoint(object.x, object.y, lift_z, orientation,
                           tool_z_offset),
      linkPoseForToolPoint(object.place_x, object.place_y, lift_z, orientation,
                           tool_z_offset),
      linkPoseForToolPoint(object.place_x, object.place_y, release_target_z,
                           orientation, tool_z_offset),
      linkPoseForToolPoint(object.place_x, object.place_y, retract_target_z,
                           orientation, tool_z_offset),
  };
}

/**
 * stackOffset() — 获取堆叠偏移（仅最后一个物体生效）
 *
 *  码放多个物体时，先放的物体被后放的压住，最后一个物体不需要额外偏移，
 *  但若已有物体在目标位置，最后一个需要抬高避免碰撞。
 */
double stackOffset(bool is_last) {
  return is_last ? kLastObjectHeightOffset : 0.0;
}

} // namespace

// ============================================================================
//  PickNode 类
//  管理所有运行时依赖的 ROS2 客户端（Action / Service）
// ============================================================================

/**
 * PickNode
 *
 *  继承 rclcpp::Node，负责：
 *  1. 创建所有必需的 ROS2 客户端（夹爪 Action，Gazebo 状态 Service，
 *     吸附/分离 Service）
 *  2. 提供高层封装方法（openGripper / attachObject / detachObject）
 *  3. 提供运行时依赖检查与诊断
 *
 *  【客户端列表】
 *    gripper_action_client_  → /gripper_controller/follow_joint_trajectory
 *      └─ 通过 FollowJointTrajectory Action 控制夹爪开合
 *    get_entity_client_      → /get_entity_state
 *      └─ 询问 Gazebo 获取物体的实时位置
 *    attach_client_          → /piper/attach
 *      └─ 在 Gazebo 中将物体吸附到末端
 *    detach_client_          → /piper/detach
 *      └─ 将物体从末端分离
 */
class PickNode : public rclcpp::Node {
public:
  PickNode()
      : Node(kNodeName,
             rclcpp::NodeOptions()
                 .automatically_declare_parameters_from_overrides(true)) {
    // 夹爪控制：通过 FollowJointTrajectory Action 发送位置命令。
    // 该 Action 接口由 Gazebo 中的 gripper_controller
    // （JointTrajectoryController）提供，与 MoveIt 使用同一接口。
    gripper_action_client_ = rclcpp_action::create_client<
        control_msgs::action::FollowJointTrajectory>(
        this, "/gripper_controller/follow_joint_trajectory");

    // Gazebo 物体状态查询服务
    get_entity_client_ =
        create_client<gazebo_msgs::srv::GetEntityState>("/get_entity_state");

    // 物体吸附 / 分离服务
    attach_client_ =
        create_client<piper_gazebo::srv::AttachDetach>("/piper/attach");
    detach_client_ =
        create_client<piper_gazebo::srv::AttachDetach>("/piper/detach");
  }

  /**
   * waitForRuntimeDependencies() — 等待所有运行时依赖就绪
   *
   *  在倒计时 timeout 内，以 5Hz 轮询检测以下四项是否全部可用：
   *    - Gazebo 夹爪 Action Server
   *    - /get_entity_state Service
   *    - /piper/attach Service
   *    - /piper/detach Service
   *
   *  超时后调用 reportMissingRuntimeDependency() 输出诊断日志。
   *
   *  @param timeout  超时时长
   *  @return true=全部就绪, false=超时
   */
  bool waitForRuntimeDependencies(const std::chrono::seconds timeout) {
    const auto deadline = now() + rclcpp::Duration(timeout);
    rclcpp::Rate rate(5);
    bool wait_reported = false;

    while (rclcpp::ok() && now() < deadline) {
      const bool gripper_ready =
          gripper_action_client_->wait_for_action_server(1ms);
      const bool gazebo_state_ready = get_entity_client_->service_is_ready();
      const bool attach_ready = attach_client_->service_is_ready();
      const bool detach_ready = detach_client_->service_is_ready();

      if (gripper_ready && gazebo_state_ready && attach_ready && detach_ready) {
        return true;
      }

      if (!wait_reported) {
        RCLCPP_INFO(get_logger(), "Waiting for Gazebo, gripper controller, "
                                  "and /piper/attach /piper/detach services.");
        wait_reported = true;
      }
      rate.sleep();
    }

    reportMissingRuntimeDependency();
    return false;
  }

  /**
   * openGripper() — 张开夹爪
   *
   *  发送 joint7=0.035, joint8=-0.035 使夹爪两侧张开。
   *  正值表示张开宽度（米），两个关节对称运动。
   */
  void openGripper() {
    commandGripper(0.035, -0.035);
    rclcpp::sleep_for(500ms);
  }

  /**
   * readObjectPosition() — 从 Gazebo 读取物体的当前位置
   *
   *  通过 /get_entity_state 服务获取 Gazebo 场景中物体的位置。
   *  由于物体可能被碰撞移动，必须在每次抓取前重新读取。
   *
   *  @param name   物体的 Gazebo 模型名称
   *  @param point  [输出] 物体的位置（世界坐标系）
   *  @return true=读取成功, false=超时或 Gazebo 返回错误
   */
  bool readObjectPosition(const std::string &name,
                          geometry_msgs::msg::Point &point) {
    if (!get_entity_client_->wait_for_service(5s)) {
      RCLCPP_ERROR(get_logger(),
                   "Gazebo /get_entity_state service is not available.");
      return false;
    }

    auto request =
        std::make_shared<gazebo_msgs::srv::GetEntityState::Request>();
    request->name = name;
    request->reference_frame = "world";

    auto future = get_entity_client_->async_send_request(request);
    if (future.wait_for(3s) != std::future_status::ready) {
      RCLCPP_ERROR(get_logger(), "Timed out reading Gazebo entity %s.",
                   name.c_str());
      return false;
    }

    const auto response = future.get();
    if (!response->success) {
      RCLCPP_ERROR(get_logger(), "Gazebo could not read state for %s.",
                   name.c_str());
      return false;
    }

    point = response->state.pose.position;
    return true;
  }

  /**
   * attachObject() — 将物体吸附到末端
   *
   *  调用 /piper/attach 服务，在 Gazebo 中创建一个固定关节
   *  将物体 Link 固定在机器人末端 Link 上。
   */
  bool attachObject(const std::string &model) {
    return callAttachService(attach_client_, "attach", model);
  }

  /**
   * detachObject() — 将物体从末端分离
   *
   *  调用 /piper/detach 服务，销毁之前创建的固定关节。
   */
  bool detachObject(const std::string &model) {
    return callAttachService(detach_client_, "detach", model);
  }

private:
  /**
   * commandGripper() — 向夹爪控制器发送轨迹命令
   *
   *  夹爪由两个关节（joint7 / joint8）构成，对称运动。
   *  通过 FollowJointTrajectory Action 发送单点轨迹，
   *  等待执行完成。
   *
   *  @param joint7  joint7 目标位置（正代表张开）
   *  @param joint8  joint8 目标位置（负代表张开，与 joint7 对称）
   */
  void commandGripper(double joint7, double joint8) {
    auto goal = control_msgs::action::FollowJointTrajectory::Goal();
    goal.trajectory.joint_names = {"joint7", "joint8"};

    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = {joint7, joint8};
    point.time_from_start = rclcpp::Duration::from_seconds(1.0);
    goal.trajectory.points.push_back(point);

    auto send_goal_future = gripper_action_client_->async_send_goal(goal);
    if (send_goal_future.wait_for(3s) != std::future_status::ready) {
      RCLCPP_WARN(get_logger(), "Gripper action send timed out.");
      return;
    }

    auto goal_handle = send_goal_future.get();
    if (!goal_handle) {
      RCLCPP_WARN(get_logger(), "Gripper action was rejected.");
      return;
    }

    auto result_future = gripper_action_client_->async_get_result(goal_handle);
    if (result_future.wait_for(3s) != std::future_status::ready) {
      RCLCPP_WARN(get_logger(), "Gripper action result timed out.");
      return;
    }

    const auto result = result_future.get();
    if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
      RCLCPP_WARN(get_logger(), "Gripper action finished with code %d.",
                  static_cast<int>(result.code));
    }
  }

  /**
   * reportMissingRuntimeDependency() — 诊断输出缺失的运行时依赖
   *
   *  逐一检查四个依赖项，明确告知用户缺少哪个。
   *  注意：此函数假定之前 wait_for 已经超时，因此使用 1ms 的即刻检查。
   */
  void reportMissingRuntimeDependency() {
    if (!gripper_action_client_->wait_for_action_server(1ms)) {
      RCLCPP_ERROR(get_logger(),
                   "Missing /gripper_controller/follow_joint_trajectory "
                   "action server.");
    }
    if (!get_entity_client_->service_is_ready()) {
      RCLCPP_ERROR(get_logger(), "Missing /get_entity_state service. "
                                 "Make sure Gazebo is running.");
    }
    if (!attach_client_->service_is_ready() ||
        !detach_client_->service_is_ready()) {
      RCLCPP_ERROR(get_logger(), "Missing /piper/attach or /piper/detach. "
                                 "Check that piper_pick.world is loaded.");
    }
  }

  /**
   * callAttachService() — 调用吸附或分离服务
   *
   *  构造 AttachDetach.srv 请求，填写机器人模型/Link 和物体模型/Link，
   *  发送给 /piper/attach 或 /piper/detach，等待响应。
   *
   *  @param client     attach 或 detach 的 ServiceClient
   *  @param operation  操作名称（仅用于日志："attach"/"detach"）
   *  @param model      物体模型名称
   *  @return true=服务调用成功, false=超时或服务返回失败
   */
  bool callAttachService(
      const rclcpp::Client<piper_gazebo::srv::AttachDetach>::SharedPtr &client,
      const std::string &operation, const std::string &model) {
    if (!client->wait_for_service(5s)) {
      RCLCPP_ERROR(get_logger(), "Gazebo /piper/%s service is not available.",
                   operation.c_str());
      return false;
    }

    auto request = std::make_shared<piper_gazebo::srv::AttachDetach::Request>();
    request->robot_model = kAttachRobotModel;
    request->robot_link =
        get_parameter_or<std::string>("attach_robot_link", "link6");
    request->object_model = model;
    request->object_link = kObjectLink;

    auto future = client->async_send_request(request);
    if (future.wait_for(5s) != std::future_status::ready) {
      RCLCPP_ERROR(get_logger(), "Timed out calling /piper/%s for %s.",
                   operation.c_str(), model.c_str());
      return false;
    }

    const auto response = future.get();
    if (!response->success) {
      RCLCPP_ERROR(get_logger(), "/piper/%s failed for %s: %s",
                   operation.c_str(), model.c_str(), response->message.c_str());
      return false;
    }

    return true;
  }

  // ---- ROS2 客户端成员 ----

  /// 夹爪控制 Action Client — 发送 joint7/joint8 轨迹
  rclcpp_action::Client<control_msgs::action::FollowJointTrajectory>::SharedPtr
      gripper_action_client_;

  /// Gazebo 物体状态 Service Client — 查询物体实时位置
  rclcpp::Client<gazebo_msgs::srv::GetEntityState>::SharedPtr
      get_entity_client_;

  /// 吸附 Service Client — 将物体固定在末端
  rclcpp::Client<piper_gazebo::srv::AttachDetach>::SharedPtr attach_client_;

  /// 分离 Service Client — 将物体从末端释放
  rclcpp::Client<piper_gazebo::srv::AttachDetach>::SharedPtr detach_client_;
};

// ============================================================================
//  全局辅助函数（独立于 PickNode）
// ============================================================================

/**
 * moveLinear() — 笛卡尔直线运动（优先） + 关节空间降级
 *
 *  优先尝试 computeCartesianPath() 规划直线轨迹，因为抓取码放要求
 *  末端执行器沿直线运动以避碰。如果直线规划覆盖率不足 90%，
 *  则降级为 setPoseTarget() 做普通关节空间规划。
 *
 *  【为何降级】
 *    笛卡尔规划在奇异点附近或长距离移动时可能失败，降级到关节空间
 *    可以保证任务继续执行，尽管路径不再是直线。
 *
 *  @param node        PickNode 引用（用于日志）
 *  @param move_group  MoveIt MoveGroupInterface 引用
 *  @param target      目标位姿
 *  @param label       步骤名称（日志输出用）
 *  @return true=运动执行成功
 */
bool moveLinear(PickNode &node,
                moveit::planning_interface::MoveGroupInterface &move_group,
                const geometry_msgs::msg::Pose &target,
                const std::string &label) {
  const auto start = move_group.getCurrentPose(kEndEffectorLink).pose.position;

  std::vector<geometry_msgs::msg::Pose> waypoints{target};
  moveit_msgs::msg::RobotTrajectory trajectory;
  const double fraction = move_group.computeCartesianPath(
      waypoints, kCartesianStep, 0.0, trajectory);

  if (fraction >= kCartesianMinFraction) {
    // ── 笛卡尔规划成功，直接执行 ──
    const bool executed = static_cast<bool>(move_group.execute(trajectory));
    if (!executed) {
      RCLCPP_ERROR(node.get_logger(), "Cartesian execution failed for %s.",
                   label.c_str());
      return false;
    }

    rclcpp::sleep_for(300ms);
    return true;
  }

  // ── 笛卡尔规划覆盖率不足，降级到关节空间规划 ──
  RCLCPP_WARN(node.get_logger(),
              "Cartesian planning incomplete for %s start=(%.3f, %.3f, %.3f) "
              "target=(%.3f, %.3f, %.3f), fraction=%.3f. "
              "Falling back to regular pose planning.",
              label.c_str(), start.x, start.y, start.z, target.position.x,
              target.position.y, target.position.z, fraction);

  move_group.setStartStateToCurrentState();
  move_group.setPoseTarget(target, kEndEffectorLink);

  moveit::planning_interface::MoveGroupInterface::Plan plan;
  const bool planned = static_cast<bool>(move_group.plan(plan));
  move_group.clearPoseTargets();
  if (!planned) {
    RCLCPP_ERROR(node.get_logger(), "Pose planning fallback failed for %s.",
                 label.c_str());
    return false;
  }

  const bool executed = static_cast<bool>(move_group.execute(plan));
  if (!executed) {
    RCLCPP_ERROR(node.get_logger(),
                 "Pose planning fallback execution failed for %s.",
                 label.c_str());
    return false;
  }

  rclcpp::sleep_for(300ms);
  return true;
}

/**
 * moveJoints() — 关节空间运动（直接设置关节角度目标）
 *
 *  用于回到 home 姿态或最终零位等不需要直线约束的动作。
 *
 *  @param node        PickNode 引用（日志用）
 *  @param move_group  MoveIt MoveGroupInterface 引用
 *  @param joints      目标关节角度向量（6 个 joint）
 *  @param label       动作名称（日志用）
 *  @return true=规划并执行成功
 */
bool moveJoints(PickNode &node,
                moveit::planning_interface::MoveGroupInterface &move_group,
                const std::vector<double> &joints, const std::string &label) {
  move_group.setJointValueTarget(joints);

  moveit::planning_interface::MoveGroupInterface::Plan plan;
  const bool planned = static_cast<bool>(move_group.plan(plan));
  if (!planned) {
    RCLCPP_WARN(node.get_logger(), "Joint planning failed for %s.",
                label.c_str());
    return false;
  }

  const bool executed = static_cast<bool>(move_group.execute(plan));
  if (!executed) {
    RCLCPP_WARN(node.get_logger(), "Joint execution failed for %s.",
                label.c_str());
  }
  return executed;
}

/**
 * configureMoveGroup() — 配置 MoveIt MoveGroupInterface 的通用参数
 *
 *  设置末端执行器 Link、参考坐标系、规划时间和容差。
 *  降速以保障 Gazebo 仿真中的稳定性。
 */
void configureMoveGroup(
    moveit::planning_interface::MoveGroupInterface &move_group) {
  move_group.setEndEffectorLink(kEndEffectorLink);
  move_group.setPoseReferenceFrame("world");
  move_group.setPlanningTime(5.0);
  move_group.setGoalPositionTolerance(0.02);
  move_group.setGoalOrientationTolerance(0.15);
  move_group.setMaxVelocityScalingFactor(0.2);
  move_group.setMaxAccelerationScalingFactor(0.2);
}

/**
 * waitForMoveGroupAction() — 等待 MoveIt move_group 的 Action Server 就绪
 *
 *  检查 /move_action Action Server 是否可用。
 *  这是 move_group 节点提供的核心运动规划接口。
 *
 *  @param node  ROS2 节点共享指针（用于创建 Action Client）
 *  @return true=8 秒内就绪
 */
bool waitForMoveGroupAction(const rclcpp::Node::SharedPtr &node) {
  auto move_action_client =
      rclcpp_action::create_client<moveit_msgs::action::MoveGroup>(
          node, "/move_action");
  if (move_action_client->wait_for_action_server(8s)) {
    return true;
  }

  RCLCPP_ERROR(node->get_logger(), "Missing MoveIt action server /move_action. "
                                   "Make sure move_group is running.");
  return false;
}

/**
 * updateObject() — 从 Gazebo 读取物体的实时位置并更新 Object 结构体
 *
 *  每次抓取前调用，因为物体可能在上次读取后被其他操作碰撞移动。
 *  如果物体不存在（被异常移除或名称错误），返回 false 跳过抓取。
 *
 *  @param node   PickNode 引用
 *  @param object [输入+输出] 对象，x/y/z 字段被实时位置更新
 *  @return true=更新成功
 */
bool updateObject(PickNode &node, Object &object) {
  geometry_msgs::msg::Point point;
  if (!node.readObjectPosition(object.name, point)) {
    RCLCPP_ERROR(node.get_logger(), "Required Gazebo object %s is missing.",
                 object.name.c_str());
    return false;
  }

  object.x = point.x;
  object.y = point.y;
  object.z = point.z;
  return true;
}

/**
 * cleanupObject() — 抓取失败时的清理操作
 *
 *  如果抓取流程中途失败（attach 之后），需要先 detach 再张开夹爪，
 *  避免物体以不稳定的姿态附着在末端上。
 */
void cleanupObject(PickNode &node, const std::string &object_name) {
  node.detachObject(object_name);
  node.openGripper();
}

/**
 * pickObject() — 抓取单个物体的完整 8 步骤流程
 *
 *  ┌──────┬────────────────┬─────────────────────────────────────┐
 *  │ 步数 │ 动作           │ 描述                                │
 *  ├──────┼────────────────┼─────────────────────────────────────┤
 *  │  1   │ approach       │ 从当前位置移动到物体正上方安全高度    │
 *  │  2   │ descent        │ 直线下降至抓取高度（接触物体）       │
 *  │  3   │ attach         │ 调用 /piper/attach 吸附物体          │
 *  │  4   │ lift           │ 抬升至安全高度（带物体一起）         │
 *  │  5   │ transfer       │ 水平移动到码放位置上方               │
 *  │  6   │ release        │ 下降至释放高度                      │
 *  │  7   │ detach + open  │ 张开夹爪 + 调用 /piper/detach 分离   │
 *  │  8   │ retract        │ 抬升离开码放位置                    │
 *  └──────┴────────────────┴─────────────────────────────────────┘
 *
 *  步骤 1-2、4-6、8 使用 moveLinear（笛卡尔直线优先），
 *  步骤 3、7 使用 Gazebo Service。
 *
 *  @return true=该物体抓取成功
 */
bool pickObject(PickNode &node,
                moveit::planning_interface::MoveGroupInterface &move_group,
                Object object,
                const geometry_msgs::msg::Quaternion &orientation,
                double approach_clearance, double lift_z, double grasp_z_offset,
                double min_grasp_z, double release_z, double tool_z_offset,
                bool is_last) {
  // ── 步骤 0：读取物体实时位置 ──
  if (!updateObject(node, object)) {
    return false;
  }

  // 预先张开夹爪
  node.openGripper();

  // 计算偏移和完整位姿序列
  const double release_target_z = release_z + stackOffset(is_last);
  const double retract_target_z = lift_z + stackOffset(is_last);
  const double grasp_z = std::max(object.z + grasp_z_offset, min_grasp_z);
  const auto poses = makeObjectPoses(object, orientation, approach_clearance,
                                     lift_z, grasp_z_offset, min_grasp_z,
                                     release_z, tool_z_offset, is_last);

  RCLCPP_INFO(node.get_logger(),
              "Picking %s (%s) at %.3f %.3f %.3f with virtual TCP offset %.4f",
              object.name.c_str(), object.shape.c_str(), object.x, object.y,
              object.z, tool_z_offset);

  // ── 步骤 1: approach（接近 — 从当前位置移动到物体正上方） ──
  RCLCPP_INFO(
      node.get_logger(),
      "%s step 1/8: approach TCP=(%.3f, %.3f, %.3f) link6=(%.3f, %.3f, %.3f)",
      object.name.c_str(), object.x, object.y,
      std::max(lift_z, object.z + approach_clearance),
      poses.approach.position.x, poses.approach.position.y,
      poses.approach.position.z);
  if (!moveLinear(node, move_group, poses.approach,
                  object.name + " approach")) {
    RCLCPP_ERROR(node.get_logger(), "%s FAILED at approach",
                 object.name.c_str());
    return false;
  }

  // 再次读取物体位置（接近过程中可能影响物体位置）
  if (!updateObject(node, object)) {
    return false;
  }

  // ── 步骤 2: descent（下降 — 直线下降到抓取高度） ──
  RCLCPP_INFO(
      node.get_logger(),
      "%s step 2/8: descent TCP=(%.3f, %.3f, %.3f) link6=(%.3f, %.3f, %.3f)",
      object.name.c_str(), object.x, object.y, grasp_z, poses.grasp.position.x,
      poses.grasp.position.y, poses.grasp.position.z);
  if (!moveLinear(node, move_group, poses.grasp, object.name + " descent")) {
    RCLCPP_ERROR(node.get_logger(), "%s FAILED at descent",
                 object.name.c_str());
    return false;
  }

  // ── 步骤 3: attach（吸附 — 在 Gazebo 中固定物体到末端） ──
  RCLCPP_INFO(node.get_logger(), "%s step 3/8: attach", object.name.c_str());
  if (!node.attachObject(object.name)) {
    node.openGripper();
    RCLCPP_ERROR(node.get_logger(), "%s FAILED at attach", object.name.c_str());
    return false;
  }

  // ── 步骤 4: lift（抬升 — 带物体一起抬高到安全高度） ──
  RCLCPP_INFO(node.get_logger(), "%s step 4/8: lift TCP=(%.3f, %.3f, %.3f)",
              object.name.c_str(), object.x, object.y, lift_z);
  if (!moveLinear(node, move_group, poses.lift, object.name + " lift")) {
    cleanupObject(node, object.name);
    RCLCPP_ERROR(node.get_logger(), "%s FAILED at lift", object.name.c_str());
    return false;
  }

  // ── 步骤 5: transfer（搬运 — 水平移动到码放位置上方） ──
  RCLCPP_INFO(node.get_logger(), "%s step 5/8: transfer -> (%.3f, %.3f, %.3f)",
              object.name.c_str(), object.place_x, object.place_y, lift_z);
  if (!moveLinear(node, move_group, poses.transfer,
                  object.name + " transfer")) {
    cleanupObject(node, object.name);
    RCLCPP_ERROR(node.get_logger(), "%s FAILED at transfer",
                 object.name.c_str());
    return false;
  }

  // ── 步骤 6: release（释放 — 下降到物体放置高度） ──
  RCLCPP_INFO(node.get_logger(), "%s step 6/8: release -> (%.3f, %.3f, %.3f)",
              object.name.c_str(), object.place_x, object.place_y,
              release_target_z);
  if (!moveLinear(node, move_group, poses.release, object.name + " release")) {
    cleanupObject(node, object.name);
    RCLCPP_ERROR(node.get_logger(), "%s FAILED at release",
                 object.name.c_str());
    return false;
  }

  // ── 步骤 7: detach（分离 — 松开夹爪 + 取消固定关节） ──
  RCLCPP_INFO(node.get_logger(), "%s step 7/8: open gripper + detach",
              object.name.c_str());
  node.openGripper();
  rclcpp::sleep_for(500ms);

  if (!node.detachObject(object.name)) {
    node.openGripper();
    RCLCPP_ERROR(node.get_logger(), "%s FAILED at detach", object.name.c_str());
    return false;
  }

  // ── 步骤 8: retract（收回 — 抬升离开码放位置） ──
  RCLCPP_INFO(node.get_logger(), "%s step 8/8: retract -> (%.3f, %.3f, %.3f)",
              object.name.c_str(), object.place_x, object.place_y,
              retract_target_z);
  if (!moveLinear(node, move_group, poses.retract, object.name + " retract")) {
    RCLCPP_WARN(node.get_logger(), "%s retract failed after release.",
                object.name.c_str());
  }

  return true;
}

// ============================================================================
//  main() — 程序入口
// ============================================================================

/**
 * main() — 抓取程序主入口
 *
 *  【启动流程】
 *  1. rclcpp::init — 初始化 ROS2
 *  2. 创建 PickNode 实例
 *  3. 后台线程执行 executor.spin() 处理 ROS2 回调
 *  4. 等待所有运行时依赖就绪（8 秒超时）
 *  5. 等待 MoveIt2 move_group Action 就绪（8 秒超时）
 *  6. 创建 MoveGroupInterface，配置规划参数
 *  7. 从参数服务器读取可调参数
 *  8. 回到 home 姿态（重试最多 5 次）
 *  9. 主循环：
 *     a. 最多 max_place_attempts 轮（默认 3 轮）
 *     b. 每轮遍历未完成的所有物体，尝试 pickObject()
 *     c. 成功一个就回 home 再抓下一个
 *  10. 回到零位，关机
 *
 *  @return 0=全部成功, 1=部分失败, 2=运行时依赖缺失, 3=home 运动失败
 */
int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PickNode>();

  // ── 后台 ROS2 事件循环 ──
  // 在独立线程中 spin，使 Service/Action 回调可以正常触发
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });

  auto shutdown = [&]() {
    executor.cancel();
    if (spinner.joinable()) {
      spinner.join();
    }
    rclcpp::shutdown();
  };

  // ── 等待依赖就绪 ──
  if (!node->waitForRuntimeDependencies(8s) || !waitForMoveGroupAction(node)) {
    shutdown();
    return 2;  // 启动失败：依赖缺失
  }

  // ── 初始化 MoveIt MoveGroup ──
  moveit::planning_interface::MoveGroupInterface move_group(node,
                                                            kMoveGroupName);
  configureMoveGroup(move_group);

  // ── 从参数服务器读取可调参数 ──
  // 这些参数可以通过 launch 文件或 YAML 动态调整
  const double approach_clearance =
      node->get_parameter_or<double>("approach_clearance", 0.18);
  const double lift_z = node->get_parameter_or<double>("lift_z", 0.24);
  const double grasp_z_offset =
      node->get_parameter_or<double>("grasp_z_offset", -0.010);
  const double min_grasp_z =
      node->get_parameter_or<double>("min_grasp_z", 0.045);
  const double release_z = node->get_parameter_or<double>("release_z", 0.150);
  const double tool_z_offset =
      node->get_parameter_or<double>("tool_z_offset", 0.13);
  const int max_place_attempts =
      node->get_parameter_or<int>("max_place_attempts", 3);

  // ── home 关节位置（弧度） ──
  // 该位置是机械臂的初始/预备姿态，使得后续 Cartesian 路径有足够的
  // 运动空间，避免关节限位或奇异点
  const std::vector<double> home_joints{0.0, 0.55, -0.75, 0.0, 0.55, 0.0};

  // ── 回到 home ──
  // MoveIt 的 ActionClient 首次连接 arm_controller 可能需要时间，
  // 因此重试最多 5 次，每次间隔 2 秒
  bool home_reached = false;
  for (int retry = 0; retry < 5 && !home_reached; ++retry) {
    if (retry > 0) {
      RCLCPP_INFO(node->get_logger(), "Retrying home move (attempt %d/5)...",
                  retry + 1);
      rclcpp::sleep_for(2s);
    }
    home_reached = moveJoints(*node, move_group, home_joints, "home");
  }
  if (!home_reached) {
    RCLCPP_ERROR(node->get_logger(),
                 "Failed to reach home position after 5 attempts.");
    shutdown();
    return 3;  // 启动失败：home 运动失败
  }
  rclcpp::sleep_for(300ms);

  // ── 抓取主循环 ──
  node->openGripper();
  const auto orientation =
      move_group.getCurrentPose(kEndEffectorLink).pose.orientation;

  const auto item_list = objects();
  std::set<std::string> placed_objects;  // 已成功码放的物体名称集合

  for (int attempt = 1; attempt <= max_place_attempts &&
                        placed_objects.size() < item_list.size();
       ++attempt) {
    RCLCPP_INFO(node->get_logger(),
                "Pick attempt %d/%d: %zu/%zu objects already placed.", attempt,
                max_place_attempts, placed_objects.size(), item_list.size());

    for (const auto &object : item_list) {
      if (placed_objects.count(object.name) > 0) {
        continue;  // 已经放好的物体跳过
      }

      if (pickObject(*node, move_group, object, orientation, approach_clearance,
                     lift_z, grasp_z_offset, min_grasp_z, release_z,
                     tool_z_offset, object.name == item_list.back().name)) {
        placed_objects.insert(object.name);
        RCLCPP_INFO(node->get_logger(), "%s released at drop pose (%zu/%zu).",
                    object.name.c_str(), placed_objects.size(),
                    item_list.size());

        // 回 home 再抓下一个——确保每次 Cartesian 起点一致
        if (placed_objects.size() < item_list.size()) {
          bool home_again = false;
          for (int r = 0; r < 3 && !home_again; ++r) {
            if (r > 0)
              rclcpp::sleep_for(1s);
            home_again = moveJoints(*node, move_group, home_joints,
                                    "return home after " + object.name);
          }
          if (!home_again) {
            RCLCPP_WARN(node->get_logger(),
                        "Failed to return home after %s, continuing anyway.",
                        object.name.c_str());
          }
          rclcpp::sleep_for(200ms);
        }
      }
    }
  }

  // ── 回到最终零位 ──
  const std::vector<double> final_joints{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  moveJoints(*node, move_group, final_joints, "final home");

  RCLCPP_INFO(node->get_logger(), "Placed %zu/%zu required objects.",
              placed_objects.size(), item_list.size());

  const bool all_objects_placed = placed_objects.size() == item_list.size();
  shutdown();
  return all_objects_placed ? 0 : 1;
}
