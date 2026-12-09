#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <geometry_msgs/msg/pose.hpp>
#include <thread>

static const rclcpp::Logger LOGGER = rclcpp::get_logger("SwapCubes");

class SwapCubesNode : public rclcpp::Node {
private:
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_robot_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_gripper_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread executor_thread_;

  // Gripper configuration
  const double gripper_open_value_ = 0.0;
  const double gripper_close_value_ = 0.80;  // Fully closed
  const std::string PLANNING_GROUP_ROBOT = "ur_manipulator";
  const std::string PLANNING_GROUP_GRIPPER = "gripper";

  // Approach parameters
  const double z_offset_ = 0.075;  // 7.5cm hover above cube
  const double min_cartesian_fraction_ = 0.95;
  const double end_effector_step_ = 0.005;
  const double jump_threshold_ = 0.0;

  // Cube positions from get_cube_poses.py (w.r.t base_link)
  // tray_green_cube  xyz (m): [0.1579 -0.6019 -0.8948]
  // tray_purple_cube xyz (m): [0.3301  0.2218  0.0549]
  // Cube dimensions: 0.02 x 0.02 x 0.06 (height = 0.06, so half-height = 0.03)
  struct CubePosition {
    double x, y, z;
  };

  // Target the TOP SURFACE of each cube (add half-height 0.03 to z)
  CubePosition green_cube_pos_{0.1579, -0.6019, -0.8948 + 0.03};   // Green cube initial (top surface)
  CubePosition purple_cube_pos_{0.3301, 0.2218, 0.0549 + 0.03};    // Purple cube initial (top surface)
  CubePosition green_tray_place_{0.1579, -0.6019, -0.8948 + 0.03}; // Place purple in green tray
  CubePosition purple_tray_place_{0.3301, 0.2218, 0.0549 + 0.03};  // Place green in purple tray

public:
  SwapCubesNode() : Node("swap_cubes_node") {
    RCLCPP_INFO(LOGGER, "Swap Cubes Node Created");
  }

  void initialize() {
    RCLCPP_INFO(LOGGER, "Initializing Swap Cubes Node...");

    // Initialize executor
    executor_.add_node(this->shared_from_this());
    executor_thread_ = std::thread([this]() { this->executor_.spin(); });
    executor_thread_.detach();

    // Initialize move group for robot arm
    move_group_robot_ = std::make_shared<
        moveit::planning_interface::MoveGroupInterface>(
        this->shared_from_this(), PLANNING_GROUP_ROBOT);
    move_group_robot_->setPlanningTime(5.0);
    move_group_robot_->setNumPlanningAttempts(5);

    // Initialize move group for gripper
    move_group_gripper_ = std::make_shared<
        moveit::planning_interface::MoveGroupInterface>(
        this->shared_from_this(), PLANNING_GROUP_GRIPPER);
    move_group_gripper_->setPlanningTime(2.0);

    RCLCPP_INFO(LOGGER, "Swap Cubes Node Initialized Successfully");
  }

  // ==================== Main Execution ====================
  bool run_swap_sequence() {
    RCLCPP_INFO(LOGGER, "Starting Cube Swap Sequence...");

    // Go to home position
    if (!go_to_home()) {
      RCLCPP_ERROR(LOGGER, "Failed to reach home position");
      return false;
    }

    // Pick green cube and place in purple tray
    RCLCPP_INFO(LOGGER, "=== PHASE 1: Pick Green Cube ===");
    if (!pick_and_place(green_cube_pos_, green_tray_place_, "green")) {
      RCLCPP_ERROR(LOGGER, "Failed to pick and place green cube");
      return false;
    }

    // Pick purple cube and place in green tray
    RCLCPP_INFO(LOGGER, "=== PHASE 2: Pick Purple Cube ===");
    if (!pick_and_place(purple_cube_pos_, purple_tray_place_, "purple")) {
      RCLCPP_ERROR(LOGGER, "Failed to pick and place purple cube");
      return false;
    }

    // Return to home
    if (!go_to_home()) {
      RCLCPP_ERROR(LOGGER, "Failed to return to home");
      return false;
    }

    RCLCPP_INFO(LOGGER, "✅ Cube Swap Sequence Completed Successfully!");
    return true;
  }

  // ==================== Main Pick & Place Logic ====================
  bool pick_and_place(CubePosition pick_pos, CubePosition place_pos,
                       const std::string& cube_name) {
    RCLCPP_INFO(LOGGER, "Picking %s cube at (%.3f, %.3f, %.3f)",
                cube_name.c_str(), pick_pos.x, pick_pos.y, pick_pos.z);

    // 1. Move to pregrasp (hover above cube)
    if (!go_to_pregrasp(pick_pos.x, pick_pos.y, pick_pos.z)) {
      RCLCPP_ERROR(LOGGER, "Failed to reach pregrasp position");
      return false;
    }

    // 2. Open gripper
    if (!open_gripper()) {
      RCLCPP_ERROR(LOGGER, "Failed to open gripper");
      return false;
    }

    // 3. Approach cube
    if (!move_cartesian(0.0, 0.0, -z_offset_)) {
      RCLCPP_ERROR(LOGGER, "Failed to approach cube");
      return false;
    }

    // 4. Close gripper
    if (!close_gripper()) {
      RCLCPP_ERROR(LOGGER, "Failed to close gripper");
      return false;
    }

    // 5. Retreat upward
    if (!move_cartesian(0.0, 0.0, +z_offset_)) {
      RCLCPP_ERROR(LOGGER, "Failed to retreat");
      return false;
    }

    // 6. Move to place position (hover above placement spot)
    RCLCPP_INFO(LOGGER, "Moving to placement position for %s cube",
                cube_name.c_str());
    if (!go_to_pregrasp(place_pos.x, place_pos.y, place_pos.z)) {
      RCLCPP_ERROR(LOGGER, "Failed to reach placement position");
      return false;
    }

    // 7. Lower cube onto placement spot
    if (!move_cartesian(0.0, 0.0, -z_offset_)) {
      RCLCPP_ERROR(LOGGER, "Failed to lower cube at placement spot");
      return false;
    }

    // 8. Open gripper to release
    if (!open_gripper()) {
      RCLCPP_ERROR(LOGGER, "Failed to release cube");
      return false;
    }

    // 9. Retreat after release
    if (!move_cartesian(0.0, 0.0, +z_offset_)) {
      RCLCPP_ERROR(LOGGER, "Failed to retreat after release");
      return false;
    }

    RCLCPP_INFO(LOGGER, "✅ Successfully placed %s cube", cube_name.c_str());
    return true;
  }

  // ==================== Robot Movements ====================
  bool go_to_home() {
    RCLCPP_INFO(LOGGER, "Moving to Home Position...");
    move_group_robot_->setNamedTarget("home");

    moveit::planning_interface::MoveGroupInterface::Plan plan;
    if (!plan_trajectory_robot(plan)) {
      RCLCPP_ERROR(LOGGER, "Failed to plan to home");
      return false;
    }

    return execute_trajectory_robot(plan);
  }

  bool go_to_pregrasp(double gx, double gy, double gz) {
    RCLCPP_INFO(LOGGER, "Moving to Pregrasp Position (%.3f, %.3f, %.3f)",
                gx, gy, gz);

    // Set target pose (hover above cube)
    geometry_msgs::msg::Pose target_pose;
    target_pose.position.x = gx;
    target_pose.position.y = gy;
    target_pose.position.z = gz + z_offset_;
    target_pose.orientation.x = 0.0;
    target_pose.orientation.y = 0.707107;  // 90 degrees pitch
    target_pose.orientation.z = 0.0;
    target_pose.orientation.w = 0.707107;

    move_group_robot_->setPoseTarget(target_pose);

    moveit::planning_interface::MoveGroupInterface::Plan plan;
    if (!plan_trajectory_robot(plan)) {
      RCLCPP_ERROR(LOGGER, "Failed to plan to pregrasp");
      return false;
    }

    return execute_trajectory_robot(plan);
  }

  bool move_cartesian(double dx, double dy, double dz) {
    RCLCPP_INFO(LOGGER, "Cartesian Move (dx=%.3f, dy=%.3f, dz=%.3f)", dx, dy, dz);

    std::vector<geometry_msgs::msg::Pose> waypoints;

    // Current pose
    auto current_pose = move_group_robot_->getCurrentPose().pose;
    waypoints.push_back(current_pose);

    // Target pose (offset from current)
    geometry_msgs::msg::Pose target = current_pose;
    target.position.x += dx;
    target.position.y += dy;
    target.position.z += dz;
    waypoints.push_back(target);

    // Plan cartesian path
    moveit_msgs::msg::RobotTrajectory trajectory;
    double fraction = move_group_robot_->computeCartesianPath(
        waypoints, end_effector_step_, jump_threshold_, trajectory);

    if (fraction < min_cartesian_fraction_) {
      RCLCPP_ERROR(LOGGER, "Cartesian path only %.2f%% achievable",
                   fraction * 100.0);
      return false;
    }

    return execute_trajectory_robot_direct(trajectory);
  }

  // ==================== Gripper Control ====================
  bool open_gripper() {
    RCLCPP_INFO(LOGGER, "Opening Gripper...");
    move_group_gripper_->setMaxVelocityScalingFactor(1.0);
    move_group_gripper_->setMaxAccelerationScalingFactor(1.0);

    if (!setup_joint_value_gripper(gripper_open_value_)) {
      return false;
    }

    moveit::planning_interface::MoveGroupInterface::Plan plan;
    if (!plan_trajectory_gripper(plan)) {
      RCLCPP_ERROR(LOGGER, "Failed to plan gripper open");
      return false;
    }

    if (!execute_trajectory_gripper(plan)) {
      return false;
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    RCLCPP_INFO(LOGGER, "Gripper Opened");
    return true;
  }

  bool close_gripper() {
    RCLCPP_INFO(LOGGER, "Closing Gripper...");
    move_group_gripper_->setMaxVelocityScalingFactor(1.0);
    move_group_gripper_->setMaxAccelerationScalingFactor(1.0);

    if (!setup_joint_value_gripper(gripper_close_value_)) {
      RCLCPP_ERROR(LOGGER, "Gripper close value rejected");
      return false;
    }

    moveit::planning_interface::MoveGroupInterface::Plan plan;
    if (!plan_trajectory_gripper(plan)) {
      RCLCPP_ERROR(LOGGER, "Gripper Planning Failed");
      return false;
    }

    if (!execute_trajectory_gripper(plan)) {
      return false;
    }

    // ⭐ CRITICAL: Wait for gripper to settle and grip firmly
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    RCLCPP_INFO(LOGGER, "Gripper Closed");
    return true;
  }

  // ==================== Helper Methods ====================
  bool setup_joint_value_gripper(double value) {
    std::vector<double> joint_positions(3);
    joint_positions[0] = value;  // Left knuckle
    joint_positions[1] = value;  // Right knuckle (mimic should handle this)
    joint_positions[2] = 0.0;    // Placeholder

    if (!move_group_gripper_->setJointValueTarget(joint_positions)) {
      RCLCPP_ERROR(LOGGER, "Gripper joint value target rejected");
      return false;
    }
    return true;
  }

  bool plan_trajectory_robot(
      moveit::planning_interface::MoveGroupInterface::Plan& plan) {
    if (move_group_robot_->plan(plan) !=
        moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_ERROR(LOGGER, "Robot Planning Failed");
      return false;
    }
    return true;
  }

  bool execute_trajectory_robot(
      const moveit::planning_interface::MoveGroupInterface::Plan& plan) {
    if (move_group_robot_->execute(plan) !=
        moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_ERROR(LOGGER, "Robot Execution Failed");
      return false;
    }
    return true;
  }

  bool execute_trajectory_robot_direct(
      const moveit_msgs::msg::RobotTrajectory& trajectory) {
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    plan.trajectory_ = trajectory;
    return execute_trajectory_robot(plan);
  }

  bool plan_trajectory_gripper(
      moveit::planning_interface::MoveGroupInterface::Plan& plan) {
    if (move_group_gripper_->plan(plan) !=
        moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_ERROR(LOGGER, "Gripper Planning Failed (error code -27)");
      return false;
    }
    return true;
  }

  bool execute_trajectory_gripper(
      const moveit::planning_interface::MoveGroupInterface::Plan& plan) {
    if (move_group_gripper_->execute(plan) !=
        moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_ERROR(LOGGER, "Gripper Execution Failed");
      return false;
    }
    return true;
  }
};

// ==================== Main ====================
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  auto node = std::make_shared<SwapCubesNode>();

  // Initialize after shared_ptr is set up
  node->initialize();

  // Run swap sequence
  if (!node->run_swap_sequence()) {
    RCLCPP_ERROR(LOGGER, "❌ Cube Swap Failed!");
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}