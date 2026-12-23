#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>

#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/node_options.hpp"
#include <moveit_msgs/msg/display_robot_state.hpp>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <memory>
#include <string>
#include <thread>
#include <vector>

static const rclcpp::Logger LOGGER = rclcpp::get_logger("swap_cubes_real");
static const std::string PLANNING_GROUP_ROBOT = "ur_manipulator";
static const std::string PLANNING_GROUP_GRIPPER = "gripper";

class PickAndPlaceTrajectory {
public:
  // Waypoint structure
  struct Waypoint {
    std::string name;
    double x, y, z;        // Cartesian position
    double qx, qy, qz, qw; // Quaternion
    std::string type;      // "cartesian" or "joint"
    std::vector<double> joint_angles;
  };

  PickAndPlaceTrajectory(rclcpp::Node::SharedPtr base_node_)
      : base_node_(base_node_) {
    RCLCPP_INFO(LOGGER, "Constructer Called");

    rclcpp::NodeOptions options;
    options.automatically_declare_parameters_from_overrides(true);

    move_group_node_ = rclcpp::Node::make_shared("move_group_node", options);

    executor_.add_node(move_group_node_);

    std::thread([this]() { this->executor_.spin(); }).detach();

    move_group_robot_ = std::make_shared<MoveGroupInterface>(
        move_group_node_, PLANNING_GROUP_ROBOT);
    move_group_gripper_ = std::make_shared<MoveGroupInterface>(
        move_group_node_, PLANNING_GROUP_GRIPPER);

    // get initial state of robot & gripper
    joint_model_group_robot_ =
        move_group_robot_->getCurrentState()->getJointModelGroup(
            PLANNING_GROUP_ROBOT);

    joint_model_group_gripper_ =
        move_group_gripper_->getCurrentState()->getJointModelGroup(
            PLANNING_GROUP_GRIPPER);

    // get current state of robot and gripper
    current_state_robot_ = move_group_robot_->getCurrentState(10);
    current_state_robot_->copyJointGroupPositions(joint_model_group_robot_,
                                                  joint_group_positions_robot_);

    current_state_gripper_ = move_group_gripper_->getCurrentState(10);
    current_state_gripper_->copyJointGroupPositions(
        joint_model_group_gripper_, joint_group_positions_gripper_);

    // set start state of gripper to current state
    move_group_gripper_->setStartStateToCurrentState();

    RCLCPP_INFO(LOGGER, "Planning Frame: %s",
                move_group_robot_->getPlanningFrame().c_str());
    RCLCPP_INFO(LOGGER, "End Effector Link: %s",
                move_group_robot_->getEndEffectorLink().c_str());

    std::vector<std::string> group_names =
        move_group_robot_->getJointModelGroupNames();

    for (long unsigned int i = 0; i < group_names.size(); i++) {
      RCLCPP_INFO(LOGGER, "Group %ld %s", i, group_names[i].c_str());
    }

    // get current state of robot
    current_state_robot_ = move_group_robot_->getCurrentState(10);
    current_state_robot_->copyJointGroupPositions(joint_model_group_robot_,
                                                  joint_group_positions_robot_);

    move_group_robot_->setStartStateToCurrentState();
    move_group_gripper_->setStartStateToCurrentState();
    // indicate initialization
    RCLCPP_INFO(LOGGER, "Class Initialized: Pick And Place Trajectory");
  }

  bool rotate_gripper_z(double angle_rad) {
    RCLCPP_INFO(LOGGER, "Rotating gripper by %.2f radians (%.1f degrees)",
                angle_rad, angle_rad * 180.0 / M_PI);

    // Get current pose
    auto current_pose = move_group_robot_->getCurrentPose().pose;

    // Apply rotation around Z-axis (yaw)
    // Quaternion rotation formula: rotate current quat by angle around Z
    tf2::Quaternion quat_current;
    tf2::fromMsg(current_pose.orientation, quat_current);

    tf2::Quaternion quat_rotation;
    quat_rotation.setRPY(0, 0, angle_rad); // Rotation around Z

    tf2::Quaternion quat_result = quat_rotation * quat_current;

    // Set target with rotated orientation
    target_pose_robot_ = current_pose;
    target_pose_robot_.orientation = tf2::toMsg(quat_result);

    if (!move_group_robot_->setPoseTarget(target_pose_robot_)) {
      RCLCPP_ERROR(LOGGER, "Failed to set rotated pose target");
      return false;
    }

    plan_trajectory_kinematics();
    return execute_trajectory_kinematics();
  }

  // Full pick-and-place sequence.
  //   (gx, gy, gz) = grasp point of the end-effector link (tool0) in the
  //   planning frame. The arm first hovers z_offset_ above it, then descends
  //   straight down. Returns false as soon as any step fails.
  bool execute_trajectory_plan_green_to_purple(
      double gx = 0.3301, double gy = 0.0018, double gz = 0.180, double yaw = 0,
      double empty_x = 0, double empty_y = 0, double empty_z = 0,
      double empty_yaw = 0) {

    RCLCPP_INFO(LOGGER, "Place Green to Purple Tray");

    move_group_robot_->setMaxVelocityScalingFactor(0.5);
    // hover 7.5 cm above grasp point (tool0 at z = 0.282 m)
    go_to_pregrasp_waypoint(gx, gy, gz + 0.20);

    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    // 3️⃣ ORIENT GRIPPER (align with object yaw)
    RCLCPP_INFO(LOGGER, "→ Rotating gripper to yaw=%.2f rad", yaw);
    if (!rotate_gripper_z(yaw)) {
      RCLCPP_WARN(LOGGER, "⚠️ Rotation failed, continuing");
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    if (!open_gripper()) {
      return false;
    }

    // descend 7.5 cm straight down (tool0 lands at z = 0.207 m -> fingertips at
    // z = 0.055 m)
    RCLCPP_INFO(LOGGER, "Approaching...");
    if (!move_cartesian(0.0, 0.0, -z_offset_)) {
      return false;
    }

    if (!close_gripper()) {
      return false;
    }

    // retreat 7.5 cm straight up (tool0 returns to z = 0.282 m)
    RCLCPP_INFO(LOGGER, "Retreating...");
    if (!move_cartesian(0.0, 0.0, +z_offset_ + 0.40)) {
      return false;
    }

    RCLCPP_INFO(LOGGER, "Move to another Tray ...");

    // gx = 0.275;
    //   gy = 0.27
    //  gz = 0.055 + 0.150;
    //  hover 7.5 cm above grasp point (tool0 at z = 0.282 m)

    go_to_pregrasp_waypoint(empty_x, empty_y, empty_z + 0.20);

    if (!rotate_gripper_z(empty_yaw)) {
      RCLCPP_WARN(LOGGER, "⚠️ Rotation failed, continuing");
    }

    RCLCPP_INFO(LOGGER, "Approaching...");

    if (!move_cartesian(0.0, 0.0, -z_offset_)) {
      return false;
    }

    if (!open_gripper()) {
      return false;
    }

    RCLCPP_INFO(LOGGER, "Retreating...");
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    if (!move_cartesian(0.0, 0.0, +z_offset_ + 0.40)) {
      return false;
    }
    // wait for few seconds
    // std::this_thread::sleep_for(std::chrono::milliseconds(1000));
#if 0
    RCLCPP_INFO(LOGGER, "Go back Home ...");

    if (!go_to_home()) {
      return false;
    }
#endif
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    RCLCPP_INFO(LOGGER, "Place Green to Purple Tray Completed");
    return true;
  }

  bool execute_trajectory_plan_purple_to_green(
      double gx = 0.3301, double gy = 0.0018, double gz = 0.180, double yaw = 0,
      double dest_x = 0, double dest_y = 0, double dest_z = 0,
      double dest_yaw = 0) {

    RCLCPP_INFO(LOGGER, "Place Purple to Green Tray");

    // reset_joint();
    RCLCPP_INFO(LOGGER, "Reset Joint for Purple **** ");

    go_to_pregrasp_waypoint(gx, gy, gz + 0.20);

    // 3️⃣ ORIENT GRIPPER (align with object yaw)
    RCLCPP_INFO(LOGGER, "→ Rotating gripper to yaw=%.2f rad", yaw);
    if (!rotate_gripper_z(yaw)) {
      RCLCPP_WARN(LOGGER, "⚠️ Rotation failed, continuing");
    }

    if (!open_gripper()) {
      return false;
    }

    move_group_robot_->setMaxVelocityScalingFactor(0.15); // 15%
    move_group_robot_->setMaxAccelerationScalingFactor(0.15);

    // descend 7.5 cm straight down (tool0 lands at z = 0.207 m -> fingertips at
    // z = 0.055 m)
    RCLCPP_INFO(LOGGER, "Approaching...");
    if (!move_cartesian(0.0, 0.0, -z_offset_)) {
      return false;
    }

    if (!close_gripper()) {
      return false;
    }

    // retreat 7.5 cm straight up (tool0 returns to z = 0.282 m)
    RCLCPP_INFO(LOGGER, "Retreating...");
    if (!move_cartesian(0.0, 0.0, +z_offset_ + 0.40)) {
      return false;
    }

    RCLCPP_INFO(LOGGER, "Move to another Tray ...");

    go_to_pregrasp_waypoint(dest_x, dest_y, dest_z + 0.20);

    // 3️⃣ ORIENT GRIPPER (align with object yaw)
    RCLCPP_INFO(LOGGER, "→ Rotating gripper to yaw=%.2f rad", yaw);
    if (!rotate_gripper_z(dest_yaw)) {
      RCLCPP_WARN(LOGGER, "⚠️ Rotation failed, continuing");
    }

    RCLCPP_INFO(LOGGER, "Approaching...");

    if (!move_cartesian(0.0, 0.0, -z_offset_)) {
      return false;
    }

    if (!open_gripper()) {
      return false;
    }

    RCLCPP_INFO(LOGGER, "Retreating...");

    if (!move_cartesian(0.0, 0.0, +z_offset_ + 0.40)) {
      return false;
    }
    // wait for few seconds

    RCLCPP_INFO(LOGGER, "Go back Home ...");

    if (!go_to_home()) {
      return false;
    }

    RCLCPP_INFO(LOGGER, "Place Purple to Green Tray Completed");
    return true;
  }

private:
  // -------------------------------------------------------------------------
  // High-level steps. Each one returns false if planning or execution failed.
  // -------------------------------------------------------------------------

  bool reset_joint() {
    if (!setup_joint_value_target(+0.0000, -1.5708, +1.5708, -1.5708, -1.5708,
                                  +0.0000)) {
      return false;
    }
#if 1
    if (!setup_joint_value_target(+0.0000, -1.5708, +1.5708, 0.0000, 0.0000,
                                  +0.0000)) {
      return false;
    }
#endif
    plan_trajectory_kinematics();
    return execute_trajectory_kinematics();
  }

  bool go_to_home() {
    RCLCPP_INFO(LOGGER, "Going to Home Position...");
#if 0
    if (!setup_joint_value_target(+0.0000, -1.5708, +1.5708, -1.5708, -1.5708,
                                  +0.0000)) {
      return false;
    }
#endif

    if (!setup_joint_value_target(+0.0000,    // [0] shoulder_pan
                                  -1.5700,    // [1] shoulder_lift
                                  +0.0000,    // [2] elbow
                                  +0.0000,    // [3] wrist_2
                                  +0.0000,    // [4] wrist_3
                                  -1.5699)) { // [5] wrist_1
      return false;
    }

    plan_trajectory_kinematics();
    return execute_trajectory_kinematics();
  }

  bool go_to_pregrasp_waypoint(double gx, double gy, double gz) {
    // Create waypoint on-the-fly
    Waypoint hover_wp = {"pregrasp_hover",
                         gx,
                         gy,
                         gz, // Position: z_offset_ above grasp
                         -1.0,
                         0.0,
                         0.0,
                         0.0, // Orientation: pointing down
                         "cartesian",
                         {}};

    return execute_waypoint(hover_wp);
  }

  // Execute a single waypoint
  bool execute_waypoint(const Waypoint &wp) {
    RCLCPP_INFO(LOGGER, "Executing waypoint: %s (%.3f, %.3f, %.3f)",
                wp.name.c_str(), wp.x, wp.y, wp.z);

    if (wp.type == "cartesian") {
      if (!setup_goal_pose_target(wp.x, wp.y, wp.z, wp.qx, wp.qy, wp.qz,
                                  wp.qw)) {
        return false;
      }
      plan_trajectory_kinematics();
      return execute_trajectory_kinematics();
    } else if (wp.type == "joint") {
      /* if (!setup_joint_value_target(wp.joint_angles[0], wp.joint_angles[1],
                                     wp.joint_angles[2], wp.joint_angles[3],
                                     wp.joint_angles[4], wp.joint_angles[5])) {
         return false;
       } */
      // plan_trajectory_kinematics();
      // return execute_trajectory_kinematics();
    }
    return false;
  }
  // Hover z_offset_ above the grasp point with the tool pointing down.
  // Note: gz is the height of tool0 (the flange), not of the fingertips. If you
  // know the object's height, add the flange-to-fingertip distance to it.
  bool go_to_pregrasp(double gx, double gy, double gz) {
    // gx += 1.0;
    //  gy /= 2;
    // gz = 0.0;
    RCLCPP_INFO(LOGGER,
                "Going to Pregrasp Position x=%.3f y=%.3f z=%.3f (%.3f m above "
                "grasp point)",
                gx, gy, gz, z_offset_);
    if (!setup_goal_pose_target(gx, gy, gz + z_offset_, -1.0, 0.0, 0.0, 0.0)) {
      RCLCPP_ERROR(LOGGER, "Could not set the pregrasp pose target");
      return false;
    }
    plan_trajectory_kinematics();
    return execute_trajectory_kinematics();
  }

  // Rotate the base to +90 deg, keep all other joints where they are.
  bool go_to_place() {
    RCLCPP_INFO(LOGGER, "Going to Place Position...");
    current_state_robot_ = move_group_robot_->getCurrentState(10);
    if (!current_state_robot_) {
      RCLCPP_ERROR(LOGGER, "Could not read the current robot state");
      return false;
    }
    current_state_robot_->copyJointGroupPositions(joint_model_group_robot_,
                                                  joint_group_positions_robot_);
    if (!setup_joint_value_target(
            +1.5708, joint_group_positions_robot_[1],
            joint_group_positions_robot_[2], joint_group_positions_robot_[3],
            joint_group_positions_robot_[4], joint_group_positions_robot_[5])) {
      return false;
    }
    plan_trajectory_kinematics();
    return execute_trajectory_kinematics();
  }

  // Straight-line move relative to the current end-effector pose.
  bool move_cartesian(double dx, double dy, double dz) {
    RCLCPP_INFO(LOGGER, "Cartesian move: dx=%.3f dy=%.3f dz=%.3f", dx, dy, dz);
    setup_waypoints_target(dx, dy, dz);
    plan_trajectory_cartesian();
    return execute_trajectory_cartesian();
  }

  bool open_gripper() {
    RCLCPP_INFO(LOGGER, "Opening Gripper...");
    if (!setup_named_pose_gripper("gripper_open")) {
      // setNamedTarget() has already logged that 'open' does not exist
      log_gripper_named_targets();
      RCLCPP_WARN(LOGGER, "Falling back to gripper joint value %.3f",
                  gripper_open_value_);
      if (!setup_joint_value_gripper(gripper_open_value_)) {
        return false;
      }
    }
    plan_trajectory_gripper();
    if (!execute_trajectory_gripper()) {
      return false;
    }
    RCLCPP_INFO(LOGGER, "Gripper Opened");
    return true;
  }

  bool close_gripper() {
    RCLCPP_INFO(LOGGER, "Closing Gripper...");
    move_group_gripper_->setMaxVelocityScalingFactor(0.7);
    move_group_gripper_->setMaxAccelerationScalingFactor(0.7);
    if (!setup_joint_value_gripper(gripper_close_value_)) {
      return false;
    }
    plan_trajectory_gripper();
    // If your gripper controller reports an error when the fingers stall on
    // the object, relax the check inside execute_trajectory_gripper().
    if (!execute_trajectory_gripper()) {
      return false;
    }
    // ← ADD THIS: Wait for gripper to fully close and grip
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    RCLCPP_INFO(LOGGER, "Gripper Closed");
    return true;
  }

  // -------------------------------------------------------------------------
  // Robot arm helpers
  // -------------------------------------------------------------------------
  bool setup_goal_pose_target(double pos_x, double pos_y, double pos_z,
                              double quat_x, double quat_y, double quat_z,
                              double quat_w) {
    // set the pose values for end effector of robot arm
    target_pose_robot_.position.x = pos_x;
    target_pose_robot_.position.y = pos_y;
    target_pose_robot_.position.z = pos_z;
    target_pose_robot_.orientation.x = quat_x;
    target_pose_robot_.orientation.y = quat_y;
    target_pose_robot_.orientation.z = quat_z;
    target_pose_robot_.orientation.w = quat_w;
    return move_group_robot_->setPoseTarget(target_pose_robot_);
  }

  bool setup_joint_value_target(double angle0, double angle1, double angle2,
                                double angle3, double angle4, double angle5) {
    // set the joint values for each joint of robot arm
    joint_group_positions_robot_[0] = angle0; // Shoulder Pan
    joint_group_positions_robot_[1] = angle1; // Shoulder Lift
    joint_group_positions_robot_[2] = angle2; // Elbow
    joint_group_positions_robot_[3] = angle3; // Wrist 1
    joint_group_positions_robot_[4] = angle4; // Wrist 2
    joint_group_positions_robot_[5] = angle5; // Wrist 3
    // returns false if the target violates joint limits
    if (!move_group_robot_->setJointValueTarget(joint_group_positions_robot_)) {
      RCLCPP_ERROR(LOGGER, "Joint value target rejected (joint limits?)");
      return false;
    }
    return true;
  }

  void plan_trajectory_kinematics() {
    // plan the trajectory to target using kinematics
    auto rc = move_group_robot_->plan(kinematics_trajectory_plan_);
    plan_success_robot_ = (rc == moveit::core::MoveItErrorCode::SUCCESS);
    if (!plan_success_robot_) {
      RCLCPP_ERROR(LOGGER, "Robot Kinematics Planning Failed (error code %d)",
                   rc.val);
    }
  }

  bool execute_trajectory_kinematics() {
    // execute the planned trajectory to target using kinematics
    if (!plan_success_robot_) {
      RCLCPP_ERROR(LOGGER, "Robot Kinematics Planning Failed, not executing");
      return false;
    }
    auto rc = move_group_robot_->execute(kinematics_trajectory_plan_);
    if (rc != moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_ERROR(LOGGER, "Robot Kinematics Execution Failed (error code %d)",
                   rc.val);
      return false;
    }
    RCLCPP_INFO(LOGGER, "Robot Kinematics Trajectory Success !");
    return true;
  }

  void setup_waypoints_target(double x_delta, double y_delta, double z_delta) {
    cartesian_waypoints_.clear();
    // initially set target pose to current pose of the robot
    target_pose_robot_ = move_group_robot_->getCurrentPose().pose;
    // add the current pose to the target waypoints vector
    cartesian_waypoints_.push_back(target_pose_robot_);
    // calculate the desired pose from delta value for the axis
    target_pose_robot_.position.x += x_delta;
    target_pose_robot_.position.y += y_delta;
    target_pose_robot_.position.z += z_delta;
    // add the desired pose to the target waypoints vector
    cartesian_waypoints_.push_back(target_pose_robot_);
  }

  void plan_trajectory_cartesian() {
    // plan the trajectory to target using cartesian path
    plan_fraction_robot_ = move_group_robot_->computeCartesianPath(
        cartesian_waypoints_, end_effector_step_, jump_threshold_,
        cartesian_trajectory_plan_);
    // 0.0 to 1.0 = fraction of the path achieved, -1.0 = failure
    RCLCPP_INFO(LOGGER, "Cartesian path fraction achieved: %.2f",
                plan_fraction_robot_);
  }

  bool execute_trajectory_cartesian() {
    // execute the planned trajectory to target using cartesian path
    if (plan_fraction_robot_ < min_cartesian_fraction_) {
      RCLCPP_ERROR(LOGGER,
                   "Cartesian path fraction %.2f is below %.2f, not executing",
                   plan_fraction_robot_, min_cartesian_fraction_);
      return false;
    }
    auto rc = move_group_robot_->execute(cartesian_trajectory_plan_);
    if (rc != moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_ERROR(LOGGER, "Robot Cartesian Execution Failed (error code %d)",
                   rc.val);
      return false;
    }
    RCLCPP_INFO(LOGGER, "Robot Cartesian Trajectory Success !");
    return true;
  }

  // -------------------------------------------------------------------------
  // Gripper helpers
  // -------------------------------------------------------------------------
  bool setup_named_pose_gripper(const std::string &pose_name) {
    // set the joint values for each joint of gripper
    // based on predefined pose names; false if the name is not in the SRDF
    return move_group_gripper_->setNamedTarget(pose_name);
  }

  void log_gripper_named_targets() {
    const auto &names = move_group_gripper_->getNamedTargets();
    if (names.empty()) {
      RCLCPP_WARN(LOGGER, "Gripper group has no named targets");
    }
    for (const auto &name : names) {
      RCLCPP_INFO(LOGGER, "Gripper named target available: %s", name.c_str());
    }
  }

  bool setup_joint_value_gripper(double value) {
    // set the joint value of the gripper joint driven in the original code
    // (index 2); check move_group_gripper_->getActiveJoints() if the gripper
    // does not respond
    constexpr std::size_t kGripperJoint = 2;
    if (joint_group_positions_gripper_.size() <= kGripperJoint) {
      RCLCPP_ERROR(LOGGER, "Gripper group has only %zu joints",
                   joint_group_positions_gripper_.size());
      return false;
    }
    joint_group_positions_gripper_[kGripperJoint] = value;
    if (!move_group_gripper_->setJointValueTarget(
            joint_group_positions_gripper_)) {
      RCLCPP_ERROR(LOGGER, "Gripper joint value target rejected");
      return false;
    }
    return true;
  }

  void plan_trajectory_gripper() {
    // plan the gripper action
    auto rc = move_group_gripper_->plan(gripper_trajectory_plan_);
    plan_success_gripper_ = (rc == moveit::core::MoveItErrorCode::SUCCESS);
    if (!plan_success_gripper_) {
      RCLCPP_ERROR(LOGGER, "Gripper Planning Failed (error code %d)", rc.val);
    }
  }

  bool execute_trajectory_gripper() {
    // execute the planned gripper action
    if (!plan_success_gripper_) {
      RCLCPP_ERROR(LOGGER, "Gripper Planning Failed, not executing");
      return false;
    }
    auto rc = move_group_gripper_->execute(gripper_trajectory_plan_);
    if (rc != moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_ERROR(LOGGER, "Gripper Execution Failed (error code %d)", rc.val);
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
      rc = move_group_gripper_->execute(gripper_trajectory_plan_);
      if (rc != moveit::core::MoveItErrorCode::SUCCESS)
        return false;
    }
    RCLCPP_INFO(LOGGER, "Gripper Action Command Success !");
    return true;
  }

  using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;
  using JointModelGroup = moveit::core::JointModelGroup;
  using RobotStatePtr = moveit::core::RobotStatePtr;
  using Plan = MoveGroupInterface::Plan;
  using Pose = geometry_msgs::msg::Pose;
  using RobotTrajectory = moveit_msgs::msg::RobotTrajectory;

  // ---- tunables -----------------------------------------------------------
  // Hover height above the grasp point, also the length of the approach and
  // retreat moves (5-10 cm).
  const double z_offset_ = 0.05;
  // Only used if the 'open' named target does not exist for the gripper group.
  const double gripper_open_value_ = 0.0;
  const double gripper_close_value_ = 0.40;
  // A Cartesian path is executed only if at least this fraction was planned.
  const double min_cartesian_fraction_ = 0.5;

  rclcpp::Node::SharedPtr base_node_;
  rclcpp::Node::SharedPtr move_group_node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  Pose target_pose_robot_;

  std::shared_ptr<MoveGroupInterface> move_group_robot_;
  const JointModelGroup *joint_model_group_robot_;
  RobotStatePtr current_state_robot_;
  // declare trajectory planning variables for robot
  std::vector<double> joint_group_positions_robot_;
  std::vector<double> joint_group_positions_gripper_;

  Plan kinematics_trajectory_plan_;
  bool plan_success_robot_ = false;

  // declare move_group_interface variables for gripper
  std::shared_ptr<MoveGroupInterface> move_group_gripper_;

  // declare joint_model_group for gripper
  const JointModelGroup *joint_model_group_gripper_;

  RobotStatePtr current_state_gripper_;

  Plan gripper_trajectory_plan_;
  bool plan_success_gripper_ = false;

  // declare cartesian trajectory planning variables for robot
  std::vector<Pose> cartesian_waypoints_;
  RobotTrajectory cartesian_trajectory_plan_;
  const double jump_threshold_ = 0.0;
  const double end_effector_step_ = 0.005;
  double plan_fraction_robot_ = 0.0;

  // Store waypoints
  std::map<std::string, Waypoint> waypoints_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  std::shared_ptr<rclcpp::Node> base_node =
      std::make_shared<rclcpp::Node>("swap_cubes_real");

  PickAndPlaceTrajectory PickAndPlace(base_node);

  /*
    Ask AI

    Give me cube_locations with orientatio for green cube, purple cube and empty
    place safe near purple cube that is safe to place green cube. Factor in
    gripper open and close in determine the safe place.

    Populate the value below accordingly
  */

  /* Gree Cube Location as reported by AI Agent*/
  double green_x = 0.4155;
  double green_y = -0.0602;
  double green_z = 0.0745;
  double green_yaw = 0.107;

  /* Purple Cube Location as reported by AI Agent */
  double purple_x = 0.321;
  double purple_y = 0.200;
  double purple_z = 0.084;
  double purple_yaw = 0.145;

  /* Empty Slot Location Near Purple Cube as provided by AI Agent */
  double empty_slot_x = 0.320;
  double empty_slot_y = 0.185;
  double empty_slot_z = 0.0387;
  double empty_slot_yaw = 0.0;

  bool success = PickAndPlace.execute_trajectory_plan_green_to_purple(
      green_x, green_y, green_z, green_yaw, empty_slot_x, empty_slot_y,
      empty_slot_z, empty_slot_yaw);
#if 1
  success = PickAndPlace.execute_trajectory_plan_purple_to_green(
      purple_x, purple_y, purple_z, purple_yaw, green_x, green_y, green_z,
      green_yaw);
#endif
  rclcpp::shutdown();

  return success ? 0 : 1;
}