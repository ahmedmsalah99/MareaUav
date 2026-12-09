// bridge_node.cpp
//
// PX 4 <-> ROS 2 bridge, pure ROS 2 (LCM fully removed).
//
// The Gazebo plugins (landingPlat / Payload) now talk ROS 2 directly, so the
// old LCM plugin-input/output mirrors are gone. What remains is the PX 4 glue:
//
// What this node does:
//   * Republishes /fmu/out/vehicle_odometry as ROS 2 "vision_position_estimate"
//     (with NED->ENU axis swap). App nodes and the Gazebo plugins subscribe to
//     this; any other source (mocap, custom estimator) can publish to the same
//     topic to override.
//   * Republishes /ulisse/nav_filter/data as ROS 2 "nav_pose"
//     (with global->local lat/lon conversion using a captured home).
//   * Translates ROS 2 "local_position_sp" (nav_msgs/Odometry) to PX 4
//     /fmu/in/trajectory_setpoint, with ENU->NED swap and the slew-rate filter.
//     POSITION vs VELOCITY is read from header.frame_id ("POSITION"|"VELOCITY").
//   * Publishes /fmu/in/offboard_control_mode at 50 ms, with position/velocity
//     flags tracking the last local_position_sp type.
//   * Translates "actual_task" action enum to /drone_state (Float32) for the
//     RPi-side fsm_raspicam package.
//   * Safety (all modes). The RC flight-mode switch is read directly from
//     manual_control_setpoint.aux2 (RC_MAP_AUX2 = the same channel as
//     RC_MAP_FLTMODE), independent of PX4's mode: -1 Manual, 0 Hold, +1 Land.
//     - LAND latch: while armed, a mocap boundary breach
//       (/mocap_boundaries/input_setpoint), the switch at Land, or PX4 in Land
//       stops the offboard heartbeat and setpoints until disarm and sends PX4
//       LAND every 0.5 s (for a breach until disarm; for the switch while it
//       stays at Land, so the pilot can switch away).
//     - Switch at Hold: heartbeat and setpoints paused, Hold requested every 0.5 s.
//     Stopping the stream also makes PX4 leave offboard by itself (COM_OF_LOSS_T).
//   * Offboard start (real drone only, M2M_MODE 1/2): the pilot arms; this node
//     then requests offboard every 0.5 s while armed, /mission/ready is true, the
//     RC "offboard allowed" switch (PX4 RC_MAP_AUX1) is on, guidance setpoints
//     are fresh and no LAND is latched. Once PX4 is in offboard it stops asking
//     for the rest of the flight: the switch and later mode changes are left to
//     the pilot. RC_MAP_OFFB_SW must be 0 so PX4 doesn't enter offboard by itself.
//
// Moved out of the bridge:
//   * The landingPlat/Payload plugins now subscribe to ROS 2 directly
//     (vision_position_estimate, nav_pose, Landing_Site/pose_cmd,
//      release_payload_feedback, /fmu/out/vehicle_gps_position) and publish
//      Landing_Site/pose themselves — no LCM mirror needed.
//   * battery / camera_info / state / nav_task_status: apps read PX 4 / sensor
//     topics directly.

#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>

// PX 4
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/manual_control_setpoint.hpp>
#include <std_msgs/msg/bool.hpp>
#include <mocap_boundaries_check/msg/input_setpoint.hpp>

// Standard / ulisse
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/float32.hpp>
#include <ulisse_msgs/msg/nav_filter_data.hpp>
#include <ulisse_msgs/msg/actual_task.hpp>

// Project utilities
#include "common/conversions.h"   // globalToLocalCoords, yawFromQuaternion
#include "common/common.h"        // common::actions::*
#include "common/RunMode.h"       // M2M_MODE

using namespace std::chrono_literals;
using std::placeholders::_1;

class BridgeNode : public rclcpp::Node
{
public:
  BridgeNode()
  : rclcpp::Node("ros2_px4_bridge")
  {
    auto px4_qos      = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
    auto reliable_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();

    // ==================== ROS 2 publishers ====================

    // Republisher outputs.
    vision_position_estimate_pub_ = create_publisher<px4_msgs::msg::VehicleOdometry>(
      "vision_position_estimate", px4_qos);
    nav_pose_pub_ = create_publisher<nav_msgs::msg::Odometry>(
      "nav_pose", reliable_qos);

    // PX 4 command outputs.
    trajectory_setpoint_pub_ = create_publisher<px4_msgs::msg::TrajectorySetpoint>(
      "fmu/in/trajectory_setpoint", 1);
    gt_setpoint_pub_ = create_publisher<px4_msgs::msg::TrajectorySetpoint>(
      "bridge/gt_trajectory_setpoint", 1);
    offboard_control_mode_pub_ = create_publisher<px4_msgs::msg::OffboardControlMode>(
      "fmu/in/offboard_control_mode", 1);

    // RPi-facing translator output.
    drone_state_pub_ = create_publisher<std_msgs::msg::Float32>("drone_state", 1);

    // ==================== ROS 2 subscriptions ====================

    // -- Republisher sources --
    odom_sub_ = create_subscription<px4_msgs::msg::VehicleOdometry>(
      "fmu/out/vehicle_odometry", px4_qos,
      std::bind(&BridgeNode::onPx4Odom, this, _1));
    nav_filter_sub_ = create_subscription<ulisse_msgs::msg::NavFilterData>(
      "/ulisse/nav_filter/data", reliable_qos,
      std::bind(&BridgeNode::onNavFilter, this, _1));

    // -- Cached state used by other paths --
    land_detected_sub_ = create_subscription<px4_msgs::msg::VehicleLandDetected>(
      "fmu/out/vehicle_land_detected", px4_qos,
      std::bind(&BridgeNode::onLandDetected, this, _1));

    // -- Command translator --
    local_position_sp_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "local_position_sp", reliable_qos,
      std::bind(&BridgeNode::onLocalPositionSp, this, _1));

    // -- actual_task -> /drone_state translator --
    actual_task_sub_ = create_subscription<ulisse_msgs::msg::ActualTask>(
      "actual_task", rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),  // latched: see ExecNode
      std::bind(&BridgeNode::onActualTask, this, _1));

    // -- Safety / offboard start --
    hw_ = (common::runModeFromEnv() == common::RunMode::Mocap ||
           common::runModeFromEnv() == common::RunMode::Hw);
    vehicle_command_pub_ = create_publisher<px4_msgs::msg::VehicleCommand>(
      "fmu/in/vehicle_command", px4_qos);
    vehicle_status_sub_ = create_subscription<px4_msgs::msg::VehicleStatus>(
      "fmu/out/vehicle_status_v1", px4_qos,   // PX4 1.16: VehicleStatus MESSAGE_VERSION 1 -> _v1 topic
      std::bind(&BridgeNode::onVehicleStatus, this, _1));
    boundary_sub_ = create_subscription<mocap_boundaries_check::msg::InputSetpoint>(
      "mocap_boundaries/input_setpoint", rclcpp::SensorDataQoS(),
      std::bind(&BridgeNode::onBoundary, this, _1));
    manual_control_sub_ = create_subscription<px4_msgs::msg::ManualControlSetpoint>(
      "fmu/out/manual_control_setpoint", px4_qos,
      std::bind(&BridgeNode::onManualControl, this, _1));
    mission_ready_sub_ = create_subscription<std_msgs::msg::Bool>(
      "mission/ready", reliable_qos,
      std::bind(&BridgeNode::onMissionReady, this, _1));

    // ==================== Timers ====================

    // Offboard heartbeat (50 ms, matches old bridge).
    offboard_timer_ = create_wall_timer(
      50ms, std::bind(&BridgeNode::publishOffboardMode, this));

    RCLCPP_INFO(get_logger(), "Bridge node ready");
  }

private:
  // RC flight-mode switch position (channel read via manual_control_setpoint.aux2).
  enum class ModeSwitch { Unknown, Manual, Hold, Land };

  // ===================== Republisher: PX 4 odom -> ENU =====================

  void onPx4Odom(const px4_msgs::msg::VehicleOdometry::SharedPtr msg)
  {
    px4_msgs::msg::VehicleOdometry out = *msg;
    // NED -> ENU axis swap.
    out.position[0] =  msg->position[1];
    out.position[1] =  msg->position[0];
    out.position[2] = -msg->position[2];
    out.velocity[0] =  msg->velocity[1];
    out.velocity[1] =  msg->velocity[0];
    out.velocity[2] = -msg->velocity[2];
    // Orientation: the original bridge passed q[] through unchanged when writing
    // to LCM geometry::pose. Preserve that behavior — if you want a proper
    // frame-rotation on the quaternion, do it here.
    vision_position_estimate_pub_->publish(out);

    last_drone_pose_enu_ = out;  // cache for gt_setpoint
  }

  // ===================== Republisher: nav_filter -> nav_pose ===================

  void onNavFilter(const ulisse_msgs::msg::NavFilterData::SharedPtr msg)
  {
    if (first_nav_state_) {
      nav_home_lat_ = msg->inertialframe_linear_position.latitude;
      nav_home_lon_ = msg->inertialframe_linear_position.longitude;
      RCLCPP_INFO(get_logger(), "NAV home lat=%.7f lon=%.7f", nav_home_lat_, nav_home_lon_);
      first_nav_state_ = false;
    }

    double coords[3] = {
      msg->inertialframe_linear_position.longitude,
      msg->inertialframe_linear_position.latitude,
      0.0
    };
    double home[3] = {nav_home_lon_, nav_home_lat_, 0.0};
    globalToLocalCoords(coords, home);

    nav_msgs::msg::Odometry out;
    out.header.stamp = this->now();
    out.header.frame_id = "local";
    out.pose.pose.position.x = coords[0];
    out.pose.pose.position.y = coords[1];
    out.pose.pose.position.z = 0.0;

    out.twist.twist.linear.x = msg->bodyframe_linear_velocity[0];
    out.twist.twist.linear.y = msg->bodyframe_linear_velocity[1];
    out.twist.twist.linear.z = msg->bodyframe_linear_velocity[2];

    Eigen::Quaternionf q =
      Eigen::AngleAxisf(msg->bodyframe_angular_position.roll,  Eigen::Vector3f::UnitX()) *
      Eigen::AngleAxisf(msg->bodyframe_angular_position.pitch, Eigen::Vector3f::UnitY()) *
      Eigen::AngleAxisf(msg->bodyframe_angular_position.yaw,   Eigen::Vector3f::UnitZ());
    out.pose.pose.orientation.w = q.w();
    out.pose.pose.orientation.x = q.x();
    out.pose.pose.orientation.y = q.y();
    out.pose.pose.orientation.z = q.z();

    nav_pose_pub_->publish(out);
  }

  // ===================== Cached state callbacks =====================

  void onLandDetected(const px4_msgs::msg::VehicleLandDetected::SharedPtr msg)
  {
    landed_ = msg->landed;
  }

  // ===================== Command translator =====================
  // ROS 2 nav_msgs/Odometry on "local_position_sp" -> PX 4 TrajectorySetpoint.
  // header.frame_id selects POSITION vs VELOCITY. ENU -> NED on the way out.

  void onLocalPositionSp(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    last_sp_time_ = now();
    if (streamStopped()) return;   // safety LAND / RC Hold: send PX4 no setpoints
    px4_msgs::msg::TrajectorySetpoint setpoint;
    setpoint.timestamp = this->now().nanoseconds() / 1000;

    if (msg->header.frame_id == "POSITION") {
      const rclcpp::Time current_time = get_clock()->now();
      // ENU -> NED target.
      double target[3];
      target[0] =  msg->pose.pose.position.y;
      target[1] =  msg->pose.pose.position.x;
      target[2] = -msg->pose.pose.position.z;

      if (first_pos_sp_) {
        pos_sp_last_time_ = current_time;
        prev_pos_sp_[0] = target[0];
        prev_pos_sp_[1] = target[1];
        prev_pos_sp_[2] = target[2];
        first_pos_sp_ = false;
      }

      const double dt = (current_time - pos_sp_last_time_).seconds();
      pos_sp_last_time_ = current_time;

      if (dt <= 0.0 || dt > 0.5) {
        // Big dt jump (or first frame): snap.
        for (int i = 0; i < 3; ++i) {
          setpoint.position[i] = target[i];
          prev_pos_sp_[i]      = target[i];
        }
      } else {
        const double max_step_xy = kMaxVelocityXY * dt;
        const double max_step_z  = kMaxVelocityZ  * dt;
        for (int i = 0; i < 3; ++i) {
          const double max_step = (i == 2) ? max_step_z : max_step_xy;
          double error = target[i] - prev_pos_sp_[i];
          if      (error >  max_step) error =  max_step;
          else if (error < -max_step) error = -max_step;
          setpoint.position[i] = prev_pos_sp_[i] + error;
          prev_pos_sp_[i]      = setpoint.position[i];
        }
      }

      Eigen::Quaterniond q(
        msg->pose.pose.orientation.w,
        msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z);
      setpoint.yaw = -yawFromQuaternion(q);
      // Velocity feed-forward alongside the position target, ENU -> NED.
      // Lander::run() resets XY to NaN every tick, so XY is only
      // velocity-commanded where a state sets it explicitly (INIT approach,
      // HOLD's slope); NaN passes through as NaN (position-only on that axis).
      // Z carries the heave feed-forward (0 outside COMP — see Lander::run()).
      setpoint.velocity[0] =  msg->twist.twist.linear.y;
      setpoint.velocity[1] =  msg->twist.twist.linear.x;
      setpoint.velocity[2] = -msg->twist.twist.linear.z;  // ENU -> NED

      position_enabled_ = true;
      velocity_enabled_ = false;
      trajectory_setpoint_pub_->publish(setpoint);

      // gt_setpoint: drone-position-plus-offset, preserved verbatim from the
      // original. NOTE: position[2] uses position[1] in the source, which looks
      // like a typo (should probably be -position[2]); kept as-is.
      px4_msgs::msg::TrajectorySetpoint gt;
      gt.position[0] =  last_drone_pose_enu_.position[1] + 1.0;
      gt.position[1] =  last_drone_pose_enu_.position[0];
      gt.position[2] = -last_drone_pose_enu_.position[1];  // FIXME (probably should be -position[2])
      gt_setpoint_pub_->publish(gt);
    }
    else if (msg->header.frame_id == "VELOCITY") {
      // ENU -> NED on velocity.
      setpoint.velocity[0] =  msg->twist.twist.linear.y;
      setpoint.velocity[1] =  msg->twist.twist.linear.x;
      setpoint.velocity[2] = -msg->twist.twist.linear.z;
      setpoint.position = {NAN, NAN, NAN};

      // Unlike the POSITION branch above, this was previously leaving
      // setpoint.yaw at its default-constructed value — causing a sudden yaw
      // snap whenever a POSITION setpoint (which does set yaw) was followed
      // by a VELOCITY one (e.g. HOLD/COMP -> LAND). Carry the commanded yaw
      // through here too.
      Eigen::Quaterniond qv(
        msg->pose.pose.orientation.w,
        msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z);
      setpoint.yaw = -yawFromQuaternion(qv);

      position_enabled_ = false;
      velocity_enabled_ = true;
      trajectory_setpoint_pub_->publish(setpoint);
    }
    else {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "local_position_sp: unknown frame_id '%s' (expected POSITION or VELOCITY)",
        msg->header.frame_id.c_str());
    }
  }

  // ===================== actual_task -> /drone_state =====================

  void onActualTask(const ulisse_msgs::msg::ActualTask::SharedPtr msg)
  {
    std_msgs::msg::Float32 ds;
    if      (msg->action == common::actions::LAND)        ds.data = 0;
    else if (msg->action == common::actions::SEARCH)      ds.data = 1;
    else if (msg->action == common::actions::EMERG_LAND || landed_) ds.data = 2;
    else                                                  ds.data = 3;
    drone_state_pub_->publish(ds);
  }

  // ===================== Offboard heartbeat =====================

  void publishOffboardMode()
  {
    updateSafety();
    if (streamStopped()) return;   // no heartbeat: PX4 must not stay in / re-enter offboard

    px4_msgs::msg::OffboardControlMode msg;
    msg.timestamp    = this->now().nanoseconds() / 1000;
    msg.position     = position_enabled_;
    msg.velocity     = velocity_enabled_;
    msg.acceleration = false;
    msg.attitude     = false;
    msg.body_rate    = false;
    offboard_control_mode_pub_->publish(msg);
  }

  // ===================== Safety LAND latch / offboard start =====================

  void onVehicleStatus(const px4_msgs::msg::VehicleStatus::SharedPtr msg)
  {
    const bool armed = (msg->arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED);
    if (armed_ && !armed) {
      // Disarmed: end of flight. Clear everything for the next one.
      if (land_latched_) RCLCPP_INFO(get_logger(), "[SAFETY] disarmed: LAND latch cleared");
      land_latched_ = false;
      land_forced_ = false;
      offboard_started_ = false;
    }
    armed_ = armed;
    nav_state_ = msg->nav_state;
    if (armed_ && nav_state_ == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD && !offboard_started_) {
      offboard_started_ = true;
      RCLCPP_INFO(get_logger(), "[OFFBOARD] PX4 is in offboard: no more offboard requests this flight");
    }
  }

  void onBoundary(const mocap_boundaries_check::msg::InputSetpoint::SharedPtr msg)
  {
    if (msg->out_of_mocap || msg->safety_kill) last_breach_time_ = now();
  }

  void onManualControl(const px4_msgs::msg::ManualControlSetpoint::SharedPtr msg)
  {
    rc_valid_ = msg->valid && msg->data_source == px4_msgs::msg::ManualControlSetpoint::SOURCE_RC;
    // AUX1 (RC_MAP_AUX1): offboard-allowed switch.
    offboard_allowed_ = rc_valid_ && std::isfinite(msg->aux1) && msg->aux1 > 0.5f;
    // AUX2 (RC_MAP_AUX2 = the flight-mode channel, also RC_MAP_FLTMODE): the switch
    // position itself, read independently of whatever mode PX4 is in.
    // -1 Manual, 0 Hold, +1 Land.
    if (!rc_valid_ || !std::isfinite(msg->aux2)) mode_switch_ = ModeSwitch::Unknown;
    else if (msg->aux2 >  0.5f)                  mode_switch_ = ModeSwitch::Land;
    else if (msg->aux2 < -0.5f)                  mode_switch_ = ModeSwitch::Manual;
    else                                         mode_switch_ = ModeSwitch::Hold;
    last_rc_time_ = now();
  }

  void onMissionReady(const std_msgs::msg::Bool::SharedPtr msg)
  {
    mission_ready_ = msg->data;
    last_ready_time_ = now();
  }

  bool fresh(const rclcpp::Time& t, double max_age_s)
  {
    return t.nanoseconds() != 0 && (now() - t).seconds() <= max_age_s;
  }

  // RC switch position (Unknown if the RC is lost or stale: PX4's own RC-loss failsafe handles that).
  ModeSwitch modeSwitch()
  {
    return fresh(last_rc_time_, kRcMaxAgeS) ? mode_switch_ : ModeSwitch::Unknown;
  }

  // Offboard heartbeat and setpoints are withheld while a LAND is latched or the
  // RC mode switch is at Hold. Without them PX4 also leaves offboard by itself
  // (COM_OF_LOSS_T / COM_OBL_RC_ACT), independently of the mode commands below.
  bool streamStopped()
  {
    return land_latched_ || (armed_ && modeSwitch() == ModeSwitch::Hold);
  }

  // Runs every heartbeat tick (50 ms).
  void updateSafety()
  {
    const ModeSwitch sw   = modeSwitch();
    const bool breach     = fresh(last_breach_time_, kBreachHoldS);
    const bool rc_land    = (sw == ModeSwitch::Land);
    const bool px4_landing = (nav_state_ == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LAND);

    // LAND latch: boundary breach, RC switch at Land, or PX4 already landing.
    if (armed_ && !land_latched_ && (breach || rc_land || px4_landing)) {
      land_latched_ = true;
      RCLCPP_WARN(get_logger(), "[SAFETY] LAND latched (%s): stopping offboard setpoints",
                  breach ? "mocap boundary breach" : rc_land ? "RC switch at Land" : "PX4 in Land");
      sendCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND);
      last_land_cmd_time_ = now();
    }
    // A breach keeps LAND forced until disarm; the RC switch only while it stays at Land,
    // so the pilot can move it to Manual/Hold and take over (the stream stays stopped).
    if (breach) land_forced_ = true;
    if (armed_ && land_latched_ && (land_forced_ || rc_land) &&
        (now() - last_land_cmd_time_).seconds() >= kCmdPeriodS) {
      sendCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND);
      last_land_cmd_time_ = now();
    }

    // RC switch at Hold (no LAND latched): keep asking PX4 for Hold (Loiter).
    if (armed_ && !land_latched_ && sw == ModeSwitch::Hold &&
        (now() - last_hold_cmd_time_).seconds() >= kCmdPeriodS) {
      // DO_SET_MODE: param1 = 1 (custom), param2 = 4 (AUTO), param3 = 3 (LOITER = Hold).
      sendCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, 4.0f, 3.0f);
      last_hold_cmd_time_ = now();
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "[SAFETY] RC switch at Hold: offboard stream paused, Hold requested");
    }

    // Offboard start: real drone only, never while the mode switch is at Hold/Land.
    if (!hw_ || land_latched_ || offboard_started_ || !armed_ || sw != ModeSwitch::Manual) return;
    const bool ready   = mission_ready_ && fresh(last_ready_time_, kReadyMaxAgeS);
    const bool allowed = offboard_allowed_ && fresh(last_rc_time_, kRcMaxAgeS);
    const bool sp_ok   = fresh(last_sp_time_, kSetpointMaxAgeS);
    if (ready && allowed && sp_ok && (now() - last_offboard_cmd_time_).seconds() >= kCmdPeriodS) {
      // DO_SET_MODE: param1 = 1 (custom mode), param2 = 6 (PX4 main mode OFFBOARD).
      sendCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, 6.0f);
      last_offboard_cmd_time_ = now();
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "[OFFBOARD] ready + allowed: requesting offboard");
    }
  }

  void sendCommand(uint32_t command, float param1 = NAN, float param2 = NAN, float param3 = NAN)
  {
    px4_msgs::msg::VehicleCommand cmd{};
    cmd.timestamp = now().nanoseconds() / 1000;
    cmd.command = command;
    cmd.param1 = param1;
    cmd.param2 = param2;
    cmd.param3 = param3;
    cmd.param4 = NAN;
    cmd.param5 = NAN;
    cmd.param6 = NAN;
    cmd.param7 = NAN;
    cmd.target_system = 1;
    cmd.target_component = 1;
    cmd.source_system = 1;
    cmd.source_component = 1;
    cmd.from_external = true;
    vehicle_command_pub_->publish(cmd);
  }

  // ===================== State =====================

  // Latest ENU drone pose (republisher output) used for gt_setpoint.
  px4_msgs::msg::VehicleOdometry last_drone_pose_enu_ {};
  // Latest flags used by other paths.
  bool landed_ {true};

  // Nav filter home (captured on first message).
  bool   first_nav_state_ {true};
  double nav_home_lat_    {0.0};
  double nav_home_lon_    {0.0};

  // Slew-rate state for the position command translator. Z gets its own,
  // higher limit than X/Y: it's what bounds the achievable descent/ascent
  // rate for every POSITION-type command (HOLD's INIT slope, desc()/asce(),
  // COMP), independent of whatever velocity feed-forward rides alongside it
  // in setpoint.velocity[2] -- the position target itself is what PX4 tracks,
  // so a feed-forward can't ask for more than this lets the target move.
  static constexpr double kMaxVelocityXY = 0.3;  // m/s
  static constexpr double kMaxVelocityZ  = 0.5;  // m/s
  bool         first_pos_sp_ {true};
  rclcpp::Time pos_sp_last_time_;
  double       prev_pos_sp_[3] {0.0, 0.0, 0.0};

  // Safety LAND latch / offboard start.
  static constexpr double kCmdPeriodS       = 0.5;  // re-send LAND / offboard request [s]
  static constexpr double kBreachHoldS      = 0.5;  // a breach message counts for this long [s]
  static constexpr double kReadyMaxAgeS     = 1.0;  // /mission/ready older than this = not ready [s]
  static constexpr double kRcMaxAgeS        = 0.5;  // manual_control_setpoint older than this = no RC [s]
  static constexpr double kSetpointMaxAgeS  = 0.5;  // guidance setpoints older than this = not streaming [s]
  bool hw_ {false};                 // M2M_MODE 1 or 2: offboard start handled here
  bool armed_ {false};
  uint8_t nav_state_ {0};
  bool land_latched_ {false};
  bool land_forced_ {false};       // a breach: LAND re-sent until disarm
  ModeSwitch mode_switch_ {ModeSwitch::Unknown};
  rclcpp::Time last_hold_cmd_time_ {0, 0, RCL_ROS_TIME};
  bool offboard_started_ {false};
  bool rc_valid_ {false};
  bool offboard_allowed_ {false};
  bool mission_ready_ {false};
  rclcpp::Time last_breach_time_ {0, 0, RCL_ROS_TIME};
  rclcpp::Time last_rc_time_ {0, 0, RCL_ROS_TIME};
  rclcpp::Time last_ready_time_ {0, 0, RCL_ROS_TIME};
  rclcpp::Time last_sp_time_ {0, 0, RCL_ROS_TIME};
  rclcpp::Time last_land_cmd_time_ {0, 0, RCL_ROS_TIME};
  rclcpp::Time last_offboard_cmd_time_ {0, 0, RCL_ROS_TIME};

  // Offboard mode flags reflect the type of the last accepted local_position_sp.
  bool position_enabled_ {true};
  bool velocity_enabled_ {false};

  // ---- Publishers ----
  rclcpp::Publisher<px4_msgs::msg::VehicleOdometry>::SharedPtr      vision_position_estimate_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr             nav_pose_pub_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr   trajectory_setpoint_pub_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr   gt_setpoint_pub_;
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr  offboard_control_mode_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr              drone_state_pub_;

  // ---- Subscriptions ----
  rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr      odom_sub_;
  rclcpp::Subscription<ulisse_msgs::msg::NavFilterData>::SharedPtr     nav_filter_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr  land_detected_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr             local_position_sp_sub_;
  rclcpp::Subscription<ulisse_msgs::msg::ActualTask>::SharedPtr        actual_task_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr        vehicle_status_sub_;
  rclcpp::Subscription<mocap_boundaries_check::msg::InputSetpoint>::SharedPtr boundary_sub_;
  rclcpp::Subscription<px4_msgs::msg::ManualControlSetpoint>::SharedPtr manual_control_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr                 mission_ready_sub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr          vehicle_command_pub_;

  // ---- Timers ----
  rclcpp::TimerBase::SharedPtr offboard_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<BridgeNode>());
  } catch (const std::exception & e) {
    std::cerr << "Fatal: " << e.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
