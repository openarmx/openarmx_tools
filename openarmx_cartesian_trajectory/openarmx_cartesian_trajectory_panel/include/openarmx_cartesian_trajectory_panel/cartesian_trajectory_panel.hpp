#ifndef OPENARMX_CARTESIAN_TRAJECTORY_PANEL__CARTESIAN_TRAJECTORY_PANEL_HPP_
#define OPENARMX_CARTESIAN_TRAJECTORY_PANEL__CARTESIAN_TRAJECTORY_PANEL_HPP_

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QPushButton>
#include <QSlider>
#include <QTableWidget>
#include <QTimer>
#include <QToolButton>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <moveit_msgs/msg/robot_state.hpp>
#include <moveit_msgs/srv/get_cartesian_path.hpp>
#include <openarmx_interfaces/action/follow_cartesian_trajectory.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rviz_common/panel.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace openarmx_cartesian_trajectory_panel
{
class CartesianTrajectoryPanel final : public rviz_common::Panel
{
  Q_OBJECT
public:
  explicit CartesianTrajectoryPanel(QWidget * parent = nullptr);
  ~CartesianTrajectoryPanel() override;
  void onInitialize() override;
  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;
private Q_SLOTS:
  void newTrajectory();
  void deleteTrajectory();
  void renameTrajectory();
  void addActualTcp();
  void deletePoint();
  void movePointUp();
  void movePointDown();
  void executeTrajectory();
  void planTrajectory();
  void executePlannedTrajectory();
  void clearPreview();
  void cancelTrajectory();
  void openSettings();
  void importTrajectories();
  void exportTrajectories();
  void speedScaleChanged(double value);
  void speedScaleSliderChanged(int value);
  void selectTrajectory(int row);
  void armChanged(int index);
  void modeChanged(int index);
  void spinRos();
private:
  using Action = openarmx_interfaces::action::FollowCartesianTrajectory;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Action>;
  using JointAction = control_msgs::action::FollowJointTrajectory;
  using JointGoalHandle = rclcpp_action::ClientGoalHandle<JointAction>;
  using CartesianPath = moveit_msgs::srv::GetCartesianPath;
  struct Point {
    QString name;
    geometry_msgs::msg::Pose pose;
    double linear_speed_mm_s{50.0};
    double angular_speed_deg_s{10.0};
    bool enabled{true};
  };
  struct Trajectory {
    QString name;
    QString mode{"left"};
    QString arm;
    QString base_frame;
    QString tool_frame;
    QString left_base_frame;
    QString left_tool_frame;
    QString right_base_frame;
    QString right_tool_frame;
    std::vector<Point> points;
    std::vector<Point> left_points;
    std::vector<Point> right_points;
  };
  struct Settings {
    double default_linear_speed_mm_s{50.0};
    double default_angular_speed_deg_s{10.0};
    double speed_scale{1.0};
  };
  void createLayout();
  void applyLanguage();
  QString trUi(const QString & zh, const QString & en) const { return english_ ? en : zh; }
  void setStatusBilingual(const QString & zh, const QString & en, bool error = false);
  void updateTrajectoryList();
  void loadSelectedTrajectory();
  bool storeTable();
  void addPoint(const geometry_msgs::msg::Pose & pose);
  void addDualPoint();
  bool actualPose(geometry_msgs::msg::Pose & pose) const;
  bool actualPoseFor(const QString & base, const QString & tool, geometry_msgs::msg::Pose & pose) const;
  void refreshTimingDisplay();
  bool buildGoal(const Trajectory & trajectory, Action::Goal & goal, double & total_duration,
    double & max_linear_speed, double & max_angular_speed, QString & error) const;
  bool buildGoalFor(const QString & arm, const QString & base, const QString & tool,
    const std::vector<Point> & points, Action::Goal & goal, double & total_duration,
    double & max_linear_speed, double & max_angular_speed, QString & error) const;
  static double segmentDuration(const geometry_msgs::msg::Pose & from,
    const geometry_msgs::msg::Pose & to, double linear_speed_mm_s, double angular_speed_deg_s,
    double speed_scale);
  static bool validSpeed(double linear_speed_mm_s, double angular_speed_deg_s);
  static bool validPose(const geometry_msgs::msg::Pose & pose);
  void loadPersistentData();
  void loadSettings();
  void loadTrajectoryLibrary();
  bool saveSettings() const;
  bool saveTrajectoryLibrary() const;
  bool writeTrajectoryFile(const QString & path, const std::vector<Trajectory> & trajectories) const;
  bool readTrajectoryFile(const QString & path, std::vector<Trajectory> & trajectories,
    QString & error) const;
  static QString configDirectory();
  static QString settingsPath();
  static QString libraryPath();
  void markChanged();
  void updateSpeedSummary();
  QString selectedArm() const;
  QString selectedBaseFrame() const;
  QString selectedToolFrame() const;
  void refreshToolFrames();
  static geometry_msgs::msg::Pose fromTransform(const geometry_msgs::msg::Transform & transform);
  static void setPoseRow(QTableWidget * table, int row, const Point & point);
  static void setPoseRowAt(QTableWidget * table, int row, int offset, const Point & point);
  static bool readPoseRow(QTableWidget * table, int row, Point & point, QString & error);
  static bool readPoseRowAt(QTableWidget * table, int row, int offset, Point & point, QString & error);
  void setStatus(const QString & text, bool error = false);
  bool buildCartesianPathRequest(const Trajectory & trajectory,
    CartesianPath::Request & request, double & total_duration, QString & error) const;
  void publishPreview();
  void invalidatePreview();
  void updatePlanButtonState();

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  rclcpp_action::Client<Action>::SharedPtr action_client_;
  rclcpp_action::Client<Action>::SharedPtr active_action_client_;
  rclcpp_action::Client<Action>::SharedPtr left_action_client_;
  rclcpp_action::Client<Action>::SharedPtr right_action_client_;
  GoalHandle::SharedPtr goal_handle_;
  GoalHandle::SharedPtr right_goal_handle_;
  bool dual_left_done_{false};
  bool dual_right_done_{false};
  bool dual_success_{true};
  rclcpp_action::Client<JointAction>::SharedPtr joint_action_client_;
  rclcpp_action::Client<JointAction>::SharedPtr planned_action_client_;
  rclcpp_action::Client<JointAction>::SharedPtr left_joint_action_client_;
  rclcpp_action::Client<JointAction>::SharedPtr right_joint_action_client_;
  JointGoalHandle::SharedPtr planned_goal_handle_;
  rclcpp::Client<CartesianPath>::SharedPtr cartesian_path_client_;
  rclcpp::Publisher<moveit_msgs::msg::DisplayTrajectory>::SharedPtr display_trajectory_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_subscriber_;
  sensor_msgs::msg::JointState latest_joint_state_;
  std::chrono::steady_clock::time_point latest_joint_state_time_{};
  trajectory_msgs::msg::JointTrajectory planned_joint_trajectory_;
  moveit_msgs::msg::RobotState planned_start_state_;
  bool preview_valid_{false};
  bool planning_in_flight_{false};
  uint64_t plan_generation_{0};
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  QTimer * ros_timer_{nullptr};
  QTimer * plan_timeout_timer_{nullptr};
  QFormLayout * frame_form_layout_{nullptr};
  QLabel * title_label_{nullptr};
  QToolButton * lang_button_{nullptr};
  QLabel * mode_row_label_{nullptr};
  QLabel * right_base_row_label_{nullptr};
  QLabel * right_tool_row_label_{nullptr};
  QComboBox * arm_selector_{nullptr};
  QComboBox * mode_selector_{nullptr};
  QComboBox * base_frame_selector_{nullptr};
  QComboBox * tool_frame_selector_{nullptr};
  QComboBox * right_base_frame_selector_{nullptr};
  QComboBox * right_tool_frame_selector_{nullptr};
  QListWidget * trajectory_list_{nullptr};
  QPushButton * new_trajectory_button_{nullptr};
  QPushButton * delete_trajectory_button_{nullptr};
  QPushButton * rename_trajectory_button_{nullptr};
  QPushButton * import_trajectory_button_{nullptr};
  QPushButton * export_trajectory_button_{nullptr};
  QTableWidget * point_table_{nullptr};
  QLabel * status_label_{nullptr};
  QLabel * speed_scale_label_{nullptr};
  QLabel * speed_summary_label_{nullptr};
  QSlider * speed_scale_slider_{nullptr};
  QDoubleSpinBox * speed_scale_spin_{nullptr};
  QToolButton * settings_button_{nullptr};
  QPushButton * add_point_button_{nullptr};
  QPushButton * add_dual_point_button_{nullptr};
  QPushButton * delete_point_button_{nullptr};
  QPushButton * move_up_button_{nullptr};
  QPushButton * move_down_button_{nullptr};
  QPushButton * plan_button_{nullptr};
  QPushButton * planned_execute_button_{nullptr};
  QPushButton * clear_preview_button_{nullptr};
  QPushButton * execute_button_{nullptr};
  QPushButton * cancel_button_{nullptr};
  bool english_{false};
  QString last_status_zh_;
  QString last_status_en_;
  bool last_status_error_{false};
  std::vector<Trajectory> trajectories_;
  Settings settings_;
  bool storing_table_{false};
  int loaded_trajectory_index_{-1};
  QString current_tool_selector_arm_{"left"};
  QString last_tool_frame_scan_arm_;
  std::chrono::steady_clock::time_point last_tool_frame_scan_time_{};
};
}
#endif
