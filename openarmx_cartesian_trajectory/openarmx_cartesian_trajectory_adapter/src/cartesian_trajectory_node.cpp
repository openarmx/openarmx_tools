#include "openarmx_cartesian_trajectory_adapter/constrained_clik.hpp"

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <kinematics_interface/kinematics_interface.hpp>
#include <openarmx_interfaces/action/follow_cartesian_trajectory.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <urdf/model.h>

#include <Eigen/Geometry>
#include <pinocchio/parsers/urdf.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

class CartesianTrajectoryNode final : public rclcpp::Node
{
public:
  using CartesianAction = openarmx_interfaces::action::FollowCartesianTrajectory;
  using CartesianGoalHandle = rclcpp_action::ServerGoalHandle<CartesianAction>;
  using JointAction = control_msgs::action::FollowJointTrajectory;
  using JointGoalHandle = rclcpp_action::ClientGoalHandle<JointAction>;

  CartesianTrajectoryNode()
  : Node("openarmx_cartesian_trajectory_node")
  {
    arm_ = declare_parameter<std::string>("arm", "left");
    ik_backend_ = declare_parameter<std::string>("ik_backend", "kdl");
    execution_backend_ = declare_parameter<std::string>("execution_backend", "csp");
    joint_trajectory_controller_name_ = declare_parameter<std::string>(
      "joint_trajectory_controller_name", "");
    if (joint_trajectory_controller_name_.empty()) {
      joint_trajectory_controller_name_ = arm_ + "_joint_trajectory_controller";
    }
    base_frame_ = declare_parameter<std::string>("base_frame", "openarmx_body_link0");
    tool_frame_ = declare_parameter<std::string>("tool_frame", "");
    joint_state_topic_ = declare_parameter<std::string>("joint_state_topic", "joint_states");
    max_cartesian_speed_ = declare_parameter<double>("max_cartesian_speed", 0.1);
    max_angular_speed_ = declare_parameter<double>("max_angular_speed", 0.5);
    max_joint_speed_ = declare_parameter<double>("max_joint_speed", 1.5);
    resample_dt_ = declare_parameter<double>("resample_dt", 0.02);
    validation_mode_ = declare_parameter<std::string>("validation_mode", "strict");
    declare_parameter<double>("alpha", 0.01);
    robot_description_ = declare_parameter<std::string>("robot_description", "");

    if (arm_ != "left" && arm_ != "right") {
      throw std::runtime_error("arm must be left or right");
    }
    if (ik_backend_ != "kdl" && ik_backend_ != "pinocchio") {
      throw std::runtime_error("ik_backend must be kdl or pinocchio");
    }
    if (execution_backend_ != "csp" && execution_backend_ != "mit") {
      throw std::runtime_error("execution_backend must be csp or mit");
    }
    if (validation_mode_ != "strict" && validation_mode_ != "best_effort") {
      throw std::runtime_error("validation_mode must be strict or best_effort");
    }
    param_cb_handle_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult res;
        res.successful = true;
        for (const auto & p : params) {
          if (p.get_name() == "validation_mode") {
            const std::string val = p.as_string();
            if (val != "strict" && val != "best_effort") {
              res.successful = false;
              res.reason = "validation_mode must be 'strict' or 'best_effort'";
              return res;
            }
            validation_mode_ = val;
          }
        }
        return res;
      });
    if (tool_frame_.empty()) {
      tool_frame_ = "openarmx_" + arm_ + "_link7_pico";
    }

    joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      joint_state_topic_, rclcpp::QoS(10),
      [this](sensor_msgs::msg::JointState::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        for (std::size_t i = 0; i < message->name.size() && i < message->position.size(); ++i) {
          joint_state_[message->name[i]] = message->position[i];
        }
        joint_state_received_ = now();
      });
    description_sub_ = create_subscription<std_msgs::msg::String>(
      "robot_description", rclcpp::QoS(1).transient_local().reliable(),
      [this](std_msgs::msg::String::ConstSharedPtr message) {
        if (!initialized_ && message && !message->data.empty()) {
          robot_description_ = message->data;
          set_parameter(rclcpp::Parameter("robot_description", robot_description_));
          initialize_backend();
        }
      });

    joint_client_ = rclcpp_action::create_client<JointAction>(
      this, joint_trajectory_controller_name_ + "/follow_joint_trajectory");
    std::string cartesian_action_name = declare_parameter<std::string>("action_name", "");
    if (cartesian_action_name.empty()) {
      cartesian_action_name = arm_ + "_joint_trajectory_controller/follow_cartesian_trajectory";
    }
    cartesian_server_ = rclcpp_action::create_server<CartesianAction>(
      this, cartesian_action_name,
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const CartesianAction::Goal> goal) {
        return validate_goal(goal) ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE :
          rclcpp_action::GoalResponse::REJECT;
      },
      [this](const std::shared_ptr<CartesianGoalHandle>) {
        if (joint_goal_) {
          (void)joint_client_->async_cancel_goal(joint_goal_);
        }
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<CartesianGoalHandle> & handle) { accept_goal(handle); });

    RCLCPP_INFO(
      get_logger(), "Standalone Cartesian node ready arm=%s ik=%s backend=%s action=%s",
      arm_.c_str(), ik_backend_.c_str(), execution_backend_.c_str(),
      cartesian_action_name.c_str());
    if (!robot_description_.empty()) {
      initialize_backend();
    }
  }

private:
  struct Waypoint
  {
    Eigen::Vector3d position;
    Eigen::Quaterniond orientation;
    double time{0.0};
  };

  bool validate_goal(const std::shared_ptr<const CartesianAction::Goal> & goal) const
  {
    if (!goal || goal->trajectory.points.empty() ||
      (!goal->arm.empty() && goal->arm != arm_) ||
      goal->base_frame.empty() || goal->tool_frame.empty()) {
      return false;
    }
    if (!goal->trajectory.header.frame_id.empty() && goal->trajectory.header.frame_id != goal->base_frame) {
      return false;
    }
    bool timed = false;
    bool untimed = false;
    for (const auto & point : goal->trajectory.points) {
      if (point.transforms.size() != 1) {
        return false;
      }
      const auto & q = point.transforms.front().rotation;
      const double norm = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
      if (!std::isfinite(norm) || norm < 1e-9) {
        return false;
      }
      const bool has_time = point.time_from_start.sec != 0 || point.time_from_start.nanosec != 0;
      timed = timed || has_time;
      untimed = untimed || !has_time;
    }
    if (timed && untimed) {
      return false;
    }
    if (timed) {
      double previous = 0.0;
      for (const auto & point : goal->trajectory.points) {
        const double current = rclcpp::Duration(point.time_from_start).seconds();
        if (!std::isfinite(current) || current <= previous) {
          return false;
        }
        previous = current;
      }
    }
    return true;
  }

  bool configure_goal_frames(const CartesianAction::Goal & goal)
  {
    if (goal.base_frame.empty() || goal.tool_frame.empty()) {
      return false;
    }
    if (initialized_ && goal.base_frame == base_frame_ && goal.tool_frame == tool_frame_) {
      return true;
    }
    base_frame_ = goal.base_frame;
    tool_frame_ = goal.tool_frame;
    initialized_ = false;
    arm_joint_names_.clear();
    arm_lower_.clear();
    arm_upper_.clear();
    arm_vel_limits_.clear();
    pinocchio_joint_names_.clear();
    pinocchio_joint_indices_.clear();
    pinocchio_joint_vel_indices_.clear();
    pinocchio_model_ = pinocchio::Model();
    kinematics_.reset();
    initialize_backend();
    return initialized_;
  }

  void initialize_backend()
  {
    if (initialized_ || robot_description_.empty()) {
      return;
    }
    try {
      urdf::Model model;
      if (!model.initString(robot_description_)) {
        throw std::runtime_error("robot_description is not valid URDF");
      }
      if (!get_chain_joint_names(model, base_frame_, tool_frame_, arm_joint_names_)) {
        throw std::runtime_error("tool frame is not a descendant of base frame");
      }
      for (const auto & name : arm_joint_names_) {
        const auto joint = model.getJoint(name);
        if (!joint || !joint->limits) {
          arm_lower_.push_back(-M_PI);
          arm_upper_.push_back(M_PI);
          arm_vel_limits_.push_back(max_joint_speed_);
        } else {
          arm_lower_.push_back(joint->limits->lower);
          arm_upper_.push_back(joint->limits->upper);
          const double urdf_vel = (joint->limits->velocity > 1e-6) ? joint->limits->velocity : max_joint_speed_;
          arm_vel_limits_.push_back(std::min(urdf_vel, max_joint_speed_));
        }
      }
      if (arm_joint_names_.size() != 7) {
        throw std::runtime_error("OpenArmX Cartesian node requires exactly seven arm joints");
      }

      if (ik_backend_ == "pinocchio") {
        pinocchio::urdf::buildModelFromXML(robot_description_, pinocchio_model_, true);
        for (pinocchio::JointIndex joint_id = 1; joint_id < pinocchio_model_.njoints; ++joint_id) {
          if (pinocchio_model_.joints[joint_id].nq() == 0) {
            continue;
          }
          const auto & name = pinocchio_model_.names[joint_id];
          pinocchio_joint_names_.push_back(name);
          pinocchio_joint_indices_[name] = static_cast<int>(pinocchio_model_.idx_qs[joint_id]);
          pinocchio_joint_vel_indices_[name] = static_cast<int>(pinocchio_model_.idx_vs[joint_id]);
        }
        if (pinocchio_model_.nq == 0) {
          throw std::runtime_error("Pinocchio model has no movable joints");
        }
      }

      kinematics_loader_ = std::make_shared<pluginlib::ClassLoader<kinematics_interface::KinematicsInterface>>(
        "kinematics_interface", "kinematics_interface::KinematicsInterface");
      const std::string plugin = ik_backend_ == "kdl" ?
        "kinematics_interface_kdl/KinematicsInterfaceKDL" :
        "kinematics_interface_pinocchio/KinematicsInterfacePinocchio";
      kinematics_ = std::unique_ptr<kinematics_interface::KinematicsInterface>(
        kinematics_loader_->createUnmanagedInstance(plugin));
      if (!kinematics_->initialize(get_node_parameters_interface(), tool_frame_)) {
        throw std::runtime_error("kinematics plugin initialize() failed");
      }
      initialized_ = true;
      RCLCPP_INFO(get_logger(), "Loaded %s backend for %zu arm joints", plugin.c_str(), arm_joint_names_.size());
    } catch (const std::exception & error) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 3000, "Cartesian backend unavailable: %s", error.what());
    }
  }

  static bool get_chain_joint_names(
    const urdf::Model & model, const std::string & base, const std::string & tip,
    std::vector<std::string> & names)
  {
    names.clear();
    for (auto link = model.getLink(tip); link; link = link->getParent()) {
      if (link->name == base) {
        std::reverse(names.begin(), names.end());
        return true;
      }
      const auto & joint = link->parent_joint;
      if (joint && (joint->type == urdf::Joint::REVOLUTE ||
        joint->type == urdf::Joint::CONTINUOUS || joint->type == urdf::Joint::PRISMATIC)) {
        names.push_back(joint->name);
      }
    }
    return false;
  }

  bool read_arm_state(Eigen::VectorXd & q_arm)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (joint_state_received_.nanoseconds() == 0 || (now() - joint_state_received_).seconds() > 1.0) {
      return false;
    }
    q_arm.resize(static_cast<Eigen::Index>(arm_joint_names_.size()));
    for (std::size_t i = 0; i < arm_joint_names_.size(); ++i) {
      const auto it = joint_state_.find(arm_joint_names_[i]);
      if (it == joint_state_.end() || !std::isfinite(it->second)) {
        return false;
      }
      q_arm[static_cast<Eigen::Index>(i)] = it->second;
    }
    return true;
  }

  bool plugin_state(const Eigen::VectorXd & q_arm, Eigen::VectorXd & plugin_q)
  {
    if (ik_backend_ == "kdl") {
      plugin_q = q_arm;
      return true;
    }
    plugin_q = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(pinocchio_model_.nq));
    std::lock_guard<std::mutex> lock(state_mutex_);
    for (const auto & name : pinocchio_joint_names_) {
      const auto state = joint_state_.find(name);
      const auto index = pinocchio_joint_indices_.find(name);
      if (state != joint_state_.end() && index != pinocchio_joint_indices_.end() &&
        index->second >= 0 && index->second < plugin_q.size()) {
        plugin_q[index->second] = state->second;
      }
    }
    for (std::size_t i = 0; i < arm_joint_names_.size(); ++i) {
      const auto it = pinocchio_joint_indices_.find(arm_joint_names_[i]);
      if (it == pinocchio_joint_indices_.end()) {
        return false;
      }
      plugin_q[it->second] = q_arm[static_cast<Eigen::Index>(i)];
    }
    return true;
  }

  static Eigen::Isometry3d pose_to_transform(const Waypoint & waypoint)
  {
    Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
    transform.translation() = waypoint.position;
    transform.linear() = waypoint.orientation.toRotationMatrix();
    return transform;
  }

  static Eigen::Matrix<double, 6, 1> pose_delta(
    const Eigen::Isometry3d & current, const Eigen::Isometry3d & target)
  {
    Eigen::Matrix<double, 6, 1> delta;
    delta.head<3>() = target.translation() - current.translation();
    const Eigen::AngleAxisd rotation(target.linear() * current.linear().transpose());
    if (rotation.angle() < 1e-9) {
      delta.tail<3>().setZero();
    } else {
      delta.tail<3>() = rotation.axis() * rotation.angle();
    }
    return delta;
  }

  static Waypoint from_transform(const geometry_msgs::msg::Transform & message, double time)
  {
    Waypoint waypoint;
    waypoint.position = Eigen::Vector3d(message.translation.x, message.translation.y, message.translation.z);
    waypoint.orientation = Eigen::Quaterniond(
      message.rotation.w, message.rotation.x, message.rotation.y, message.rotation.z).normalized();
    waypoint.time = time;
    return waypoint;
  }

  static geometry_msgs::msg::Pose to_pose(const Eigen::Isometry3d & transform)
  {
    geometry_msgs::msg::Pose pose;
    pose.position.x = transform.translation().x();
    pose.position.y = transform.translation().y();
    pose.position.z = transform.translation().z();
    const Eigen::Quaterniond orientation(transform.linear());
    pose.orientation.x = orientation.x();
    pose.orientation.y = orientation.y();
    pose.orientation.z = orientation.z();
    pose.orientation.w = orientation.w();
    return pose;
  }

  bool pose_from_arm_state(const Eigen::VectorXd & arm_state, geometry_msgs::msg::Pose & pose)
  {
    Eigen::VectorXd plugin_state_values;
    if (!plugin_state(arm_state, plugin_state_values)) {
      return false;
    }
    Eigen::Isometry3d tool_transform;
    Eigen::Isometry3d base_transform;
    if (!kinematics_->calculate_link_transform(plugin_state_values, tool_frame_, tool_transform) ||
      !kinematics_->calculate_link_transform(plugin_state_values, base_frame_, base_transform)) {
      return false;
    }
    pose = to_pose(base_transform.inverse() * tool_transform);
    return true;
  }

  bool pose_from_feedback(
    const control_msgs::action::FollowJointTrajectory::Feedback & feedback,
    geometry_msgs::msg::Pose & pose)
  {
    if (feedback.actual.positions.size() != arm_joint_names_.size()) {
      return false;
    }
    Eigen::VectorXd arm_state(static_cast<Eigen::Index>(arm_joint_names_.size()));
    for (std::size_t index = 0; index < arm_joint_names_.size(); ++index) {
      arm_state[static_cast<Eigen::Index>(index)] = feedback.actual.positions[index];
    }
    return pose_from_arm_state(arm_state, pose);
  }

  bool build_trajectory(
    const CartesianAction::Goal & goal, trajectory_msgs::msg::JointTrajectory & output,
    std::vector<Waypoint> & waypoints, Eigen::VectorXd & seed, std::string & failure_message)
  {
    if (!read_arm_state(seed)) {
      failure_message = "No fresh joint state for all seven " + arm_ + " arm joints";
      RCLCPP_ERROR(get_logger(), "%s", failure_message.c_str());
      return false;
    }
    Eigen::VectorXd plugin_q;
    if (!plugin_state(seed, plugin_q)) {
      return false;
    }
    Eigen::Isometry3d current_tool_transform;
    Eigen::Isometry3d current_base_transform;
    if (!kinematics_->calculate_link_transform(plugin_q, tool_frame_, current_tool_transform) ||
      !kinematics_->calculate_link_transform(plugin_q, base_frame_, current_base_transform)) {
      return false;
    }
    const Eigen::Isometry3d current_pose = current_base_transform.inverse() * current_tool_transform;
    Waypoint current;
    current.position = current_pose.translation();
    current.orientation = Eigen::Quaterniond(current_pose.linear()).normalized();
    current.time = 0.0;

    bool timed = goal.trajectory.points.front().time_from_start.sec != 0 ||
      goal.trajectory.points.front().time_from_start.nanosec != 0;
    waypoints.push_back(current);
    double previous_time = 0.0;
    for (const auto & point : goal.trajectory.points) {
      const auto & transform = point.transforms.front();
      double time = timed ? rclcpp::Duration(point.time_from_start).seconds() : 0.0;
      Waypoint next = from_transform(transform, time);
      if (!timed) {
        const double linear = (next.position - current.position).norm();
        const double angular = current.orientation.angularDistance(next.orientation);
        time = previous_time + std::max({1.5 * linear / max_cartesian_speed_,
          1.5 * angular / max_angular_speed_, 0.02});
        next.time = time;
      }
      if (time <= previous_time) {
        return false;
      }
      waypoints.push_back(next);
      current = next;
      previous_time = time;
    }

    output.joint_names = arm_joint_names_;
    output.header.stamp = rclcpp::Time(0);
    std::vector<Eigen::VectorXd> joint_positions;
    std::vector<double> sample_times;
    std::vector<std::size_t> waypoint_sample_indices;
    joint_positions.push_back(seed);
    sample_times.push_back(0.0);

    Eigen::VectorXd q = seed;
    for (std::size_t i = 0; i < arm_joint_names_.size(); ++i) {
      q[static_cast<Eigen::Index>(i)] = std::clamp(
        q[static_cast<Eigen::Index>(i)], arm_lower_[i], arm_upper_[i]);
    }

    openarmx_cartesian_trajectory_adapter::ClikOptions clik_options;
    const std::size_t total_wps = waypoints.size() - 1;
    std::size_t failed_wp = 0;
    std::string failed_reason;
    char buf[384];

    for (std::size_t segment = 0; segment + 1 < waypoints.size(); ++segment) {
      const std::size_t wp_num = segment + 1;
      const auto & from = waypoints[segment];
      const auto & to = waypoints[segment + 1];
      const double duration = to.time - from.time;
      const double linear_dist = (to.position - from.position).norm();
      const double angular_dist = from.orientation.angularDistance(to.orientation);

      if (timed) {
        const double lin_speed = linear_dist / duration;
        const double ang_speed = angular_dist / duration;
        if (lin_speed > max_cartesian_speed_ * 1.05 || ang_speed > max_angular_speed_ * 1.05) {
          failed_wp = wp_num;
          std::snprintf(
            buf, sizeof(buf),
            "segment speed exceeded limits (linear=%.3f m/s [max %.3f], angular=%.3f rad/s "
            "[max %.3f], seg_dt=%.3fs, target=[%.3f, %.3f, %.3f])",
            lin_speed, max_cartesian_speed_, ang_speed, max_angular_speed_, duration,
            to.position.x(), to.position.y(), to.position.z());
          failed_reason = buf;
          break;
        }
      }

      const int steps = std::max({
        1,
        static_cast<int>(std::ceil(duration / resample_dt_)),
        static_cast<int>(std::ceil(linear_dist / 0.005)),
        static_cast<int>(std::ceil(angular_dist / 0.02))});

      bool seg_ok = true;
      for (int step = 1; step <= steps; ++step) {
        const double fraction = static_cast<double>(step) / static_cast<double>(steps);
        Waypoint desired;
        desired.position = from.position + fraction * (to.position - from.position);
        desired.orientation = from.orientation.slerp(fraction, to.orientation).normalized();
        const Eigen::Isometry3d desired_transform = pose_to_transform(desired);

        auto eval_fn = [this, &desired_transform](
          const Eigen::VectorXd & q_eval,
          Eigen::Matrix<double, 6, 1> & delta_out,
          Eigen::Matrix<double, 6, Eigen::Dynamic> & jac_arm_out) -> bool
        {
          Eigen::VectorXd plugin_current;
          if (!plugin_state(q_eval, plugin_current)) {
            return false;
          }
          Eigen::Isometry3d actual_tool_transform;
          Eigen::Isometry3d actual_base_transform;
          if (!kinematics_->calculate_link_transform(plugin_current, tool_frame_, actual_tool_transform) ||
            !kinematics_->calculate_link_transform(plugin_current, base_frame_, actual_base_transform))
          {
            return false;
          }
          const Eigen::Isometry3d actual = actual_base_transform.inverse() * actual_tool_transform;
          delta_out = pose_delta(actual, desired_transform);

          const Eigen::Index jac_cols = (ik_backend_ == "pinocchio")
            ? static_cast<Eigen::Index>(pinocchio_model_.nv)
            : plugin_current.size();
          Eigen::Matrix<double, 6, Eigen::Dynamic> jac_full =
            Eigen::Matrix<double, 6, Eigen::Dynamic>::Zero(6, jac_cols);
          if (!kinematics_->calculate_jacobian(plugin_current, tool_frame_, jac_full)) {
            return false;
          }

          if (ik_backend_ == "pinocchio") {
            const Eigen::Matrix3d local_rotation = actual.linear().transpose();
            delta_out.head<3>() = local_rotation * delta_out.head<3>();
            delta_out.tail<3>() = local_rotation * delta_out.tail<3>();
            jac_arm_out.resize(6, static_cast<Eigen::Index>(arm_joint_names_.size()));
            for (std::size_t i = 0; i < arm_joint_names_.size(); ++i) {
              const auto it = pinocchio_joint_vel_indices_.find(arm_joint_names_[i]);
              if (it == pinocchio_joint_vel_indices_.end() || it->second < 0 || it->second >= jac_full.cols()) {
                return false;
              }
              jac_arm_out.col(static_cast<Eigen::Index>(i)) = jac_full.col(it->second);
            }
          } else {
            const Eigen::Matrix3d root_rotation = actual_base_transform.linear();
            delta_out.head<3>() = root_rotation * delta_out.head<3>();
            delta_out.tail<3>() = root_rotation * delta_out.tail<3>();
            jac_arm_out = jac_full;
          }
          return true;
        };

        const auto step_result = openarmx_cartesian_trajectory_adapter::solve_constrained_clik_step(
          q, arm_lower_, arm_upper_, eval_fn, clik_options);
        if (!step_result.converged) {
          const double elapsed = from.time + fraction * duration;
          failed_wp = wp_num;
          std::snprintf(
            buf, sizeof(buf),
            "IK backend '%s' failed at t=%.3fs (step %d/%d, target=[%.3f, %.3f, %.3f]): %s",
            ik_backend_.c_str(), elapsed, step, steps,
            desired.position.x(), desired.position.y(), desired.position.z(),
            step_result.failure_reason.c_str());
          failed_reason = buf;
          seg_ok = false;
          break;
        }
        q = step_result.q;
        const double elapsed = from.time + fraction * duration;
        joint_positions.push_back(q);
        sample_times.push_back(elapsed);
      }
      if (!seg_ok) {
        break;
      }
      waypoint_sample_indices.push_back(sample_times.size() - 1);
    }

    if (failed_wp > 0) {
      const bool best_effort = (validation_mode_ == "best_effort");
      if (!best_effort || waypoint_sample_indices.empty()) {
        std::snprintf(
          buf, sizeof(buf),
          "[CTC %s %s] Trajectory REJECTED (%s0/%zu waypoints executed) at waypoint %zu/%zu: %s",
          execution_backend_.c_str(), validation_mode_.c_str(),
          best_effort ? "no valid prefix, " : "", total_wps, failed_wp, total_wps,
          failed_reason.c_str());
        failure_message = buf;
        RCLCPP_ERROR(get_logger(), "%s", failure_message.c_str());
        return false;
      }
      // best_effort mode: truncate cleanly to the exact end of the last valid waypoint.
      const std::size_t valid_wps = waypoint_sample_indices.size();
      const std::size_t keep_samples = waypoint_sample_indices.back() + 1;
      joint_positions.resize(keep_samples);
      sample_times.resize(keep_samples);
      waypoints.resize(valid_wps + 1);
      std::snprintf(
        buf, sizeof(buf),
        "[CTC %s best_effort] Waypoint %zu/%zu REJECTED: %s | Executing valid prefix waypoints "
        "1..%zu/%zu and stopping cleanly before waypoint %zu.",
        execution_backend_.c_str(), failed_wp, total_wps, failed_reason.c_str(),
        valid_wps, total_wps, valid_wps + 1);
      failure_message = buf;
      RCLCPP_ERROR(get_logger(), "%s", failure_message.c_str());
    }

    const double stretched_s = openarmx_cartesian_trajectory_adapter::enforce_joint_velocity_timing(
      sample_times, joint_positions, arm_vel_limits_);
    if (stretched_s > 1e-6) {
      RCLCPP_INFO(
        get_logger(),
        "Extended Cartesian trajectory duration by %.3f s (total %.3f s) to respect joint velocity limits (max %.2f rad/s)",
        stretched_s, sample_times.back(), max_joint_speed_);
      for (std::size_t seg = 0; seg < waypoint_sample_indices.size(); ++seg) {
        waypoints[seg + 1].time = sample_times[waypoint_sample_indices[seg]];
      }
    }

    output.points.reserve(joint_positions.size());
    for (std::size_t k = 0; k < joint_positions.size(); ++k) {
      output.points.push_back(make_point(joint_positions[k], sample_times[k]));
    }
    return output.points.size() > 1;
  }

  trajectory_msgs::msg::JointTrajectoryPoint make_point(const Eigen::VectorXd & q, double time) const
  {
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions.resize(static_cast<std::size_t>(q.size()));
    for (Eigen::Index i = 0; i < q.size(); ++i) {
      point.positions[static_cast<std::size_t>(i)] = q[i];
    }
    point.time_from_start = rclcpp::Duration::from_seconds(time);
    return point;
  }

  void accept_goal(const std::shared_ptr<CartesianGoalHandle> & handle)
  {
    const auto generation = ++generation_;
    if (active_goal_) {
      auto result = std::make_shared<CartesianAction::Result>();
      result->error_code = 7;
      result->message = "Preempted by a newer Cartesian goal";
      active_goal_->abort(result);
      if (joint_goal_) {
        (void)joint_client_->async_cancel_goal(joint_goal_);
      }
    }
    active_goal_ = handle;
    const auto goal = handle->get_goal();
    if (!configure_goal_frames(*goal)) {
      finish(1, "Cartesian goal 的 base/tool frame 无法在当前 URDF 中初始化", false);
      return;
    }
    trajectory_msgs::msg::JointTrajectory joint_trajectory;
    std::vector<Waypoint> waypoints;
    Eigen::VectorXd seed;
    std::string failure_message;
    if (!build_trajectory(*goal, joint_trajectory, waypoints, seed, failure_message)) {
      finish(2, failure_message.empty() ?
        "Cartesian IK failed or trajectory exceeded joint limits" : failure_message, false);
      return;
    }
    active_point_times_.clear();
    active_point_times_.reserve(waypoints.size() > 1 ? waypoints.size() - 1 : 0);
    for (std::size_t index = 1; index < waypoints.size(); ++index) {
      active_point_times_.push_back(waypoints[index].time);
    }
    active_waypoints_ = waypoints;
    active_partial_error_ = failure_message;
    if (!joint_client_->wait_for_action_server(std::chrono::milliseconds(500))) {
      finish(3, "FollowJointTrajectory action server is not available", false);
      return;
    }
    JointAction::Goal joint_goal;
    joint_goal.trajectory = joint_trajectory;
    rclcpp_action::Client<JointAction>::SendGoalOptions options;
    options.goal_response_callback = [this, generation](JointGoalHandle::SharedPtr result) {
      if (generation != generation_ || !active_goal_) return;
      joint_goal_ = result;
      if (!result) finish(4, "Downstream FollowJointTrajectory goal was rejected", false);
    };
    options.feedback_callback = [this, generation](
      JointGoalHandle::SharedPtr, const std::shared_ptr<const JointAction::Feedback> feedback) {
        if (generation != generation_ || !active_goal_) return;
        auto report = std::make_shared<CartesianAction::Feedback>();
        report->total_points = static_cast<uint32_t>(active_goal_->get_goal()->trajectory.points.size());
        const double actual_time = feedback ?
          rclcpp::Duration(feedback->actual.time_from_start).seconds() : 0.0;
        report->current_point = 0;
        for (const double point_time : active_point_times_) {
          if (actual_time + 1e-9 >= point_time) {
            ++report->current_point;
          } else {
            break;
          }
        }
        report->current_point = std::min(report->current_point, report->total_points);
        report->progress = report->total_points == 0 ? 0.0 :
          std::min(1.0, static_cast<double>(report->current_point) / report->total_points);
        if (!active_waypoints_.empty()) {
          const std::size_t target_index = std::min<std::size_t>(
            static_cast<std::size_t>(report->current_point + 1), active_waypoints_.size() - 1);
          const auto desired_transform = pose_to_transform(active_waypoints_[target_index]);
          report->desired_pose = to_pose(desired_transform);
          if (feedback && pose_from_feedback(*feedback, report->actual_pose)) {
            Eigen::Isometry3d actual_transform = Eigen::Isometry3d::Identity();
            actual_transform.translation() = Eigen::Vector3d(
              report->actual_pose.position.x, report->actual_pose.position.y,
              report->actual_pose.position.z);
            actual_transform.linear() = Eigen::Quaterniond(
              report->actual_pose.orientation.w, report->actual_pose.orientation.x,
              report->actual_pose.orientation.y, report->actual_pose.orientation.z).normalized().toRotationMatrix();
            const auto error = pose_delta(actual_transform, desired_transform);
            report->position_error = error.head<3>().norm();
            report->orientation_error = error.tail<3>().norm();
          }
        }
        report->state = "joint_trajectory_active";
        active_goal_->publish_feedback(report);
      };
    options.result_callback = [this, generation](const JointGoalHandle::WrappedResult & result) {
      if (generation != generation_ || !active_goal_) return;
      const bool downstream_ok = result.code == rclcpp_action::ResultCode::SUCCEEDED &&
        result.result && result.result->error_code == control_msgs::action::FollowJointTrajectory::Result::SUCCESSFUL;
      if (downstream_ok && !active_partial_error_.empty()) {
        finish(2, active_partial_error_, false, static_cast<uint32_t>(active_point_times_.size()));
        return;
      }
      const std::string message = downstream_ok ? "Completed" :
        (result.result ? result.result->error_string : "Downstream action returned no result");
      finish(
        downstream_ok ? 0 : 5, message, downstream_ok,
        downstream_ok ? static_cast<uint32_t>(active_point_times_.size()) : 0u);
    };
    (void)joint_client_->async_send_goal(joint_goal, options);
  }

  void finish(
    int code, const std::string & message, bool success, uint32_t completed_points = 0)
  {
    if (!active_goal_) return;
    const bool canceled = active_goal_->is_canceling();
    auto result = std::make_shared<CartesianAction::Result>();
    result->error_code = canceled ? 6 : code;
    result->message = canceled ? "Canceled by client" : message;
    result->completed_points = canceled ? 0 : completed_points;
    if (success || completed_points > 0) {
      Eigen::VectorXd arm_state;
      if (read_arm_state(arm_state)) {
        (void)pose_from_arm_state(arm_state, result->final_pose);
      }
    }
    if (canceled) {
      active_goal_->canceled(result);
    } else if (success) {
      active_goal_->succeed(result);
    } else {
      active_goal_->abort(result);
    }
    active_goal_.reset();
    joint_goal_.reset();
    active_point_times_.clear();
    active_waypoints_.clear();
    active_partial_error_.clear();
  }

  std::string arm_;
  std::string ik_backend_;
  std::string execution_backend_;
  std::string joint_trajectory_controller_name_;
  std::string base_frame_;
  std::string tool_frame_;
  std::string joint_state_topic_;
  std::string robot_description_;
  double max_cartesian_speed_{0.1};
  double max_angular_speed_{0.5};
  double max_joint_speed_{1.5};
  double resample_dt_{0.02};
  std::string validation_mode_{"strict"};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
  bool initialized_{false};
  std::vector<std::string> arm_joint_names_;
  std::vector<double> arm_lower_;
  std::vector<double> arm_upper_;
  std::vector<double> arm_vel_limits_;
  std::vector<std::string> pinocchio_joint_names_;
  std::unordered_map<std::string, int> pinocchio_joint_indices_;
  std::unordered_map<std::string, int> pinocchio_joint_vel_indices_;
  pinocchio::Model pinocchio_model_;
  std::unordered_map<std::string, double> joint_state_;
  rclcpp::Time joint_state_received_{0, 0, RCL_ROS_TIME};
  std::mutex state_mutex_;
  std::shared_ptr<pluginlib::ClassLoader<kinematics_interface::KinematicsInterface>> kinematics_loader_;
  std::unique_ptr<kinematics_interface::KinematicsInterface> kinematics_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_sub_;
  rclcpp_action::Server<CartesianAction>::SharedPtr cartesian_server_;
  rclcpp_action::Client<JointAction>::SharedPtr joint_client_;
  std::shared_ptr<CartesianGoalHandle> active_goal_;
  JointGoalHandle::SharedPtr joint_goal_;
  std::vector<double> active_point_times_;
  std::vector<Waypoint> active_waypoints_;
  std::string active_partial_error_;
  uint64_t generation_{0};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CartesianTrajectoryNode>());
  rclcpp::shutdown();
  return 0;
}
