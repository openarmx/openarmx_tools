#include <control_msgs/msg/joint_trajectory_controller_state.hpp>
#include <openarmx_cartesian_trajectory_action/speed_limit.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <openarmx_interfaces/action/follow_cartesian_trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <trajectory_msgs/msg/multi_dof_joint_trajectory.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

class CartesianTrajectoryActionNode final : public rclcpp::Node
{
public:
  using Action = openarmx_interfaces::action::FollowCartesianTrajectory;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;

  CartesianTrajectoryActionNode()
  : Node("openarmx_cartesian_trajectory_action"),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_)
  {
    arm_ = declare_parameter<std::string>("arm", "left");
    base_frame_ = declare_parameter<std::string>("base_frame", "openarmx_body_link0");
    tool_frame_ = declare_parameter<std::string>(
      "tool_frame", "openarmx_" + arm_ + "_link7_pico");
    controller_name_ = declare_parameter<std::string>(
      "controller_name", arm_ + "_joint_trajectory_controller");
    action_name_ = declare_parameter<std::string>(
      "action_name", arm_ + "_joint_trajectory_controller/follow_cartesian_trajectory");
    default_position_tolerance_ = declare_parameter<double>("position_tolerance", 0.003);
    default_orientation_tolerance_ = declare_parameter<double>("orientation_tolerance", 0.03);
    timeout_s_ = declare_parameter<double>("execution_timeout_s", 30.0);
    command_max_linear_speed_ = declare_parameter<double>("command_max_cartesian_speed", 0.1);
    command_max_angular_speed_ = declare_parameter<double>("command_max_angular_speed", 0.5);
    validation_mode_ = declare_parameter<std::string>("validation_mode", "strict");
    if (validation_mode_ != "strict" && validation_mode_ != "best_effort") {
      throw std::invalid_argument("validation_mode must be 'strict' or 'best_effort'");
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
    if (!std::isfinite(command_max_linear_speed_) || command_max_linear_speed_ <= 0.0 ||
      !std::isfinite(command_max_angular_speed_) || command_max_angular_speed_ <= 0.0)
    {
      throw std::invalid_argument("Cartesian command speed limits must be finite and positive");
    }

    reference_pub_ = create_publisher<trajectory_msgs::msg::MultiDOFJointTrajectory>(
      controller_name_ + "/cartesian_reference", rclcpp::QoS(1).reliable());
    state_sub_ = create_subscription<control_msgs::msg::JointTrajectoryControllerState>(
      controller_name_ + "/controller_state", rclcpp::QoS(5),
      [this](control_msgs::msg::JointTrajectoryControllerState::ConstSharedPtr message) {
        last_state_stamp_ = now();
        have_state_ = static_cast<bool>(message);
      });
    validation_event_sub_ = create_subscription<std_msgs::msg::String>(
      controller_name_ + "/validation_event", rclcpp::SystemDefaultsQoS(),
      [this](std_msgs::msg::String::ConstSharedPtr message) {
        if (!message) {
          return;
        }
        handle_validation_event(message->data);
      });
    action_server_ = rclcpp_action::create_server<Action>(
      this, action_name_,
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Action::Goal> goal) {
        return validate_goal(*goal) ?
          rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE :
          rclcpp_action::GoalResponse::REJECT;
      },
      [](const std::shared_ptr<GoalHandle>) {
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<GoalHandle> goal_handle) { accepted(goal_handle); });
    timer_ = create_wall_timer(
      std::chrono::milliseconds(50), [this]() { update_execution(); });
    RCLCPP_INFO(get_logger(), "Cartesian action ready: %s", action_name_.c_str());
  }

private:
  static geometry_msgs::msg::Pose transform_to_pose(
    const geometry_msgs::msg::Transform & transform)
  {
    geometry_msgs::msg::Pose pose;
    pose.position.x = transform.translation.x;
    pose.position.y = transform.translation.y;
    pose.position.z = transform.translation.z;
    pose.orientation = transform.rotation;
    return pose;
  }

  static double position_error(
    const geometry_msgs::msg::Pose & a, const geometry_msgs::msg::Pose & b)
  {
    const auto dx = a.position.x - b.position.x;
    const auto dy = a.position.y - b.position.y;
    const auto dz = a.position.z - b.position.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
  }

  static double orientation_error(
    const geometry_msgs::msg::Pose & a, const geometry_msgs::msg::Pose & b)
  {
    tf2::Quaternion qa, qb;
    tf2::fromMsg(a.orientation, qa);
    tf2::fromMsg(b.orientation, qb);
    qa.normalize();
    qb.normalize();
    return qa.angleShortestPath(qb);
  }

  bool validate_goal(const Action::Goal & goal)
  {
    if ((!goal.arm.empty() && goal.arm != arm_) ||
      (!goal.base_frame.empty() && goal.base_frame != base_frame_) ||
      (!goal.tool_frame.empty() && goal.tool_frame != tool_frame_))
    {
      return false;
    }
    const auto & trajectory = goal.trajectory;
    if (trajectory.points.empty() ||
      (!trajectory.header.frame_id.empty() && trajectory.header.frame_id != base_frame_))
    {
      return false;
    }
    bool has_explicit_time = false;
    for (const auto & point : trajectory.points) {
      if (point.transforms.size() != 1) {
        return false;
      }
      const auto & q = point.transforms.front().rotation;
      const auto norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
      if (!std::isfinite(norm) || norm < 1e-9) {
        return false;
      }
      has_explicit_time = has_explicit_time ||
        point.time_from_start.sec != 0 || point.time_from_start.nanosec != 0;
    }
    if (has_explicit_time) {
      rclcpp::Duration previous(0, 0);
      geometry_msgs::msg::Pose previous_pose;
      try {
        previous_pose = transform_to_pose(tf_buffer_.lookupTransform(
          base_frame_, tool_frame_, tf2::TimePointZero,
          tf2::durationFromSec(0.05)).transform);
      } catch (const tf2::TransformException &) {
        return false;
      }
      for (std::size_t idx = 0; idx < trajectory.points.size(); ++idx) {
        const auto & point = trajectory.points[idx];
        const rclcpp::Duration current(point.time_from_start);
        if (current <= previous) {
          RCLCPP_ERROR(
            get_logger(),
            "[CTC action %s] Trajectory REJECTED at waypoint %zu/%zu: non-increasing time_from_start (%.3fs <= %.3fs).",
            validation_mode_.c_str(), idx + 1, trajectory.points.size(),
            current.seconds(), previous.seconds());
          return false;
        }
        const auto current_pose = transform_to_pose(point.transforms.front());
        {
          const double dt = (current - previous).seconds();
          const double dx = current_pose.position.x - previous_pose.position.x;
          const double dy = current_pose.position.y - previous_pose.position.y;
          const double dz = current_pose.position.z - previous_pose.position.z;
          const double distance = std::sqrt(dx * dx + dy * dy + dz * dz);
          tf2::Quaternion q_previous, q_current;
          tf2::fromMsg(previous_pose.orientation, q_previous);
          tf2::fromMsg(current_pose.orientation, q_current);
          q_previous.normalize();
          q_current.normalize();
          const double angle = q_previous.angleShortestPath(q_current);
          if (!openarmx_cartesian_trajectory_action::segment_within_speed_limits(
              distance, angle, dt, command_max_linear_speed_, command_max_angular_speed_))
          {
            // In 'best_effort' mode, allow CTC to execute the valid waypoint prefix and log the
            // exact failing segment; reject upfront only if strict or even waypoint 1 exceeds speed.
            if (validation_mode_ != "best_effort" || idx == 0) {
              RCLCPP_ERROR(
                get_logger(),
                "[CTC action %s] Trajectory REJECTED (%s0/%zu waypoints executed) at waypoint %zu/%zu: "
                "segment speed exceeds limit (dt=%.3fs, dist=%.3fm -> avg=%.3fm/s, peak_est=%.3fm/s [max %.3fm/s], "
                "rot=%.3frad -> avg=%.3frad/s, peak_est=%.3frad/s [max %.3frad/s]).",
                validation_mode_.c_str(),
                validation_mode_ == "best_effort" ? "no valid prefix, " : "",
                trajectory.points.size(), idx + 1, trajectory.points.size(),
                dt, distance, distance / dt, 1.5 * distance / dt, command_max_linear_speed_,
                angle, angle / dt, 1.5 * angle / dt, command_max_angular_speed_);
              return false;
            }
          }
        }
        previous = current;
        previous_pose = current_pose;
      }
    }
    return true;
  }

  void accepted(const std::shared_ptr<GoalHandle> & goal_handle)
  {
    if (active_goal_) {
      auto result = std::make_shared<Action::Result>();
      result->error_code = 7;
      result->message = "Preempted by a newer Cartesian goal";
      active_goal_->abort(result);
    }
    active_goal_ = goal_handle;
    goal_ = *goal_handle->get_goal();
    if (goal_.position_tolerance <= 0.0) {
      goal_.position_tolerance = default_position_tolerance_;
    }
    if (goal_.orientation_tolerance <= 0.0) {
      goal_.orientation_tolerance = default_orientation_tolerance_;
    }
    current_point_ = 0;
    target_points_ = goal_.trajectory.points.size();
    partial_error_.clear();
    stable_ticks_ = 0;
    start_time_ = now();
    reference_pub_->publish(goal_.trajectory);
  }

  void handle_validation_event(const std::string & data)
  {
    if (!active_goal_) {
      return;
    }
    const auto p1 = data.find('|');
    if (p1 == std::string::npos) {
      return;
    }
    const std::string kind = data.substr(0, p1);
    const auto p2 = data.find('|', p1 + 1);
    const auto p3 = (p2 == std::string::npos) ? std::string::npos : data.find('|', p2 + 1);
    const std::string detail = (p3 == std::string::npos) ? "" : data.substr(p3 + 1);
    if (kind == "REJECTED") {
      finish(
        2, detail.empty() ? "Cartesian trajectory rejected by controller" : detail, false, false);
    } else if (kind == "PARTIAL" && p2 != std::string::npos) {
      try {
        const std::size_t valid_wps = std::stoull(data.substr(p1 + 1, p2 - p1 - 1));
        target_points_ = std::min<std::size_t>(valid_wps, goal_.trajectory.points.size());
        partial_error_ = detail.empty() ?
          "Cartesian trajectory partially executed in best_effort mode" : detail;
      } catch (const std::exception &) {
      }
    }
  }

  bool lookup_actual(geometry_msgs::msg::Pose & pose)
  {
    try {
      const auto transform = tf_buffer_.lookupTransform(
        base_frame_, tool_frame_, tf2::TimePointZero, tf2::durationFromSec(0.05));
      pose = transform_to_pose(transform.transform);
      return true;
    } catch (const tf2::TransformException &) {
      return false;
    }
  }

  void publish_hold()
  {
    geometry_msgs::msg::Pose actual;
    if (!lookup_actual(actual)) {
      return;
    }
    trajectory_msgs::msg::MultiDOFJointTrajectory message;
    message.header.frame_id = base_frame_;
    trajectory_msgs::msg::MultiDOFJointTrajectoryPoint point;
    geometry_msgs::msg::Transform transform;
    transform.translation.x = actual.position.x;
    transform.translation.y = actual.position.y;
    transform.translation.z = actual.position.z;
    transform.rotation = actual.orientation;
    point.transforms.push_back(transform);
    message.points.push_back(point);
    reference_pub_->publish(message);
  }

  void finish(int code, const std::string & message, bool success, bool send_hold = true)
  {
    if (!active_goal_) {
      return;
    }
    if (send_hold) {
      publish_hold();
    }
    auto result = std::make_shared<Action::Result>();
    result->error_code = code;
    result->message = message;
    result->completed_points = static_cast<uint32_t>(current_point_);
    geometry_msgs::msg::Pose actual;
    if (lookup_actual(actual)) {
      result->final_pose = actual;
    }
    if (active_goal_->is_canceling()) {
      active_goal_->canceled(result);
    } else if (success) {
      active_goal_->succeed(result);
    } else {
      active_goal_->abort(result);
    }
    active_goal_.reset();
    target_points_ = 0;
    partial_error_.clear();
  }

  void update_execution()
  {
    if (!active_goal_) {
      return;
    }
    if (active_goal_->is_canceling()) {
      finish(6, "Canceled", false);
      return;
    }
    geometry_msgs::msg::Pose actual;
    if (!lookup_actual(actual)) {
      if ((now() - start_time_).seconds() > timeout_s_) {
        finish(3, "TF unavailable during Cartesian execution", false);
      }
      return;
    }
    const auto & points = goal_.trajectory.points;
    const std::size_t effective_target = std::min(target_points_, points.size());
    while (current_point_ < effective_target) {
      const auto desired = transform_to_pose(points[current_point_].transforms.front());
      if (position_error(actual, desired) <= goal_.position_tolerance &&
        orientation_error(actual, desired) <= goal_.orientation_tolerance)
      {
        ++current_point_;
      } else {
        break;
      }
    }
    auto feedback = std::make_shared<Action::Feedback>();
    feedback->current_point = static_cast<uint32_t>(
      std::min(current_point_, points.size()));
    feedback->total_points = static_cast<uint32_t>(points.size());
    feedback->progress = points.empty() ? 0.0 :
      static_cast<double>(current_point_) / static_cast<double>(points.size());
    const auto target_index = effective_target > 0 ?
      std::min(current_point_, effective_target - 1) : 0;
    feedback->desired_pose = transform_to_pose(points[target_index].transforms.front());
    feedback->actual_pose = actual;
    feedback->position_error = position_error(actual, feedback->desired_pose);
    feedback->orientation_error = orientation_error(actual, feedback->desired_pose);
    feedback->state = current_point_ >= effective_target ? "settling" : "executing";
    active_goal_->publish_feedback(feedback);
    if (current_point_ >= effective_target &&
      feedback->position_error <= goal_.position_tolerance &&
      feedback->orientation_error <= goal_.orientation_tolerance)
    {
      ++stable_ticks_;
      if (stable_ticks_ >= 3) {
        if (partial_error_.empty()) {
          finish(0, "Cartesian trajectory completed", true);
        } else {
          finish(2, partial_error_, false, false);
        }
      }
    } else if ((now() - start_time_).seconds() > timeout_s_) {
      finish(9, "Cartesian trajectory execution timeout", false);
    }
  }

  std::string arm_;
  std::string base_frame_;
  std::string tool_frame_;
  std::string controller_name_;
  std::string action_name_;
  double default_position_tolerance_{0.003};
  double default_orientation_tolerance_{0.03};
  double timeout_s_{30.0};
  double command_max_linear_speed_{0.1};
  double command_max_angular_speed_{0.5};
  std::string validation_mode_{"strict"};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
  rclcpp::Publisher<trajectory_msgs::msg::MultiDOFJointTrajectory>::SharedPtr reference_pub_;
  rclcpp::Subscription<control_msgs::msg::JointTrajectoryControllerState>::SharedPtr state_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr validation_event_sub_;
  rclcpp_action::Server<Action>::SharedPtr action_server_;
  rclcpp::TimerBase::SharedPtr timer_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::shared_ptr<GoalHandle> active_goal_;
  Action::Goal goal_;
  rclcpp::Time start_time_;
  rclcpp::Time last_state_stamp_;
  std::size_t current_point_{0};
  std::size_t target_points_{0};
  std::string partial_error_;
  int stable_ticks_{0};
  bool have_state_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CartesianTrajectoryActionNode>());
  rclcpp::shutdown();
  return 0;
}
