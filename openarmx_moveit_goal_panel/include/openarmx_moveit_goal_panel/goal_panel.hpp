#pragma once
#include <QDoubleSpinBox>
#include <QGroupBox>
#include <QLabel>
#include <QPushButton>
#include <QTimer>
#include <QToolButton>
#include <QWidget>
#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <moveit_msgs/action/execute_trajectory.hpp>
#include <moveit_msgs/action/move_group.hpp>
#include <random>
#include <rcl_interfaces/srv/get_parameters.hpp>
#include <rcl_interfaces/srv/set_parameters_atomically.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rviz_common/panel.hpp>
#include <std_msgs/msg/string.hpp>
#include <openarmx_interfaces/msg/torque_guard_status.hpp>
#include <string>
#include <vector>

namespace openarmx_moveit_goal_panel {
class GoalPanel final : public rviz_common::Panel {
  Q_OBJECT
public:
  explicit GoalPanel(QWidget *parent = nullptr);
  ~GoalPanel() override;
  void onInitialize() override;
  void load(const rviz_common::Config &config) override;
  void save(rviz_common::Config config) const override;
private Q_SLOTS:
  void refresh();
  void openRandomSettings(const std::string &group);
  void toggleRandom(const std::string &group);
  void stopRandom();
  void stopRandom(const std::string &group);

private:
  friend class GoalPanelTestPeer;
  struct Target {
    std::string group, name;
    std::map<std::string, double> joints;
  };
  using MoveClient = rclcpp_action::Client<moveit_msgs::action::MoveGroup>;
  using ExecuteClient = rclcpp_action::Client<moveit_msgs::action::ExecuteTrajectory>;
  void loadTargets();
  void populateTargets(const std::string &group);
  void requestTarget(const Target &target, bool random);
  void sendPlan();
  void sendExecute(const moveit_msgs::msg::RobotTrajectory &trajectory);
  void finishCurrent(bool success, const QString &message);
  void scheduleRandomSelection();
  void updateControls();
  void finishStopped(const QString &message);
  void requestExecutionStop();
  void processGuard(size_t arm, const openarmx_interfaces::msg::TorqueGuardStatus &status);
  bool guardBlocksMotion(size_t arm) const;
  void enforceGuard(size_t arm, bool event_changed = false);
  void readStartTolerance(bool verify = false);
  void applyStartTolerance();
  std::vector<Target> randomTargets(const std::string &group) const;
  bool anyRandomActive() const;
  QString groupLabel(const std::string &group) const;
  void applyLanguage();
  QString trUi(const char *zh, const char *en) const;
  QString executionErrorText(int error) const;
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::chrono::steady_clock::time_point next_controls_refresh_{};
  std::array<rclcpp::Subscription<openarmx_interfaces::msg::TorqueGuardStatus>::SharedPtr,2> guard_subs_{};
  std::array<bool,2> guard_seen_{},guard_enabled_{},guard_blocked_{};
  std::array<uint64_t,2> guard_generation_{};
  std::array<uint64_t,2> guard_event_{};
  std::array<std::string,2> guard_instance_{};
  std::array<std::chrono::steady_clock::time_point,2> guard_receipt_{};
  rclcpp::Client<rcl_interfaces::srv::GetParameters>::SharedPtr params_client_;
  rclcpp::Client<rcl_interfaces::srv::GetParameters>::SharedPtr tolerance_get_client_;
  rclcpp::Client<rcl_interfaces::srv::SetParametersAtomically>::SharedPtr tolerance_set_client_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr execution_stop_publisher_;
  MoveClient::SharedPtr move_client_;
  ExecuteClient::SharedPtr execute_client_;
  rclcpp_action::ClientGoalHandle<moveit_msgs::action::MoveGroup>::SharedPtr move_handle_;
  rclcpp_action::ClientGoalHandle<moveit_msgs::action::ExecuteTrajectory>::SharedPtr
      execute_handle_;
  QTimer *spin_timer_{nullptr};
  QTimer *next_random_timer_{nullptr};
  QLabel *title_label_{nullptr};
  QToolButton *lang_button_{nullptr};
  QGroupBox *left_box_{nullptr};
  QGroupBox *right_box_{nullptr};
  QGroupBox *task_controls_box_{nullptr};
  QGroupBox *random_box_{nullptr};
  QLabel *warning_label_{nullptr};
  QLabel *status_{nullptr};
  QLabel *model_status_{nullptr};
  bool english_{false};
  bool status_has_runtime_{false};
  bool tolerance_has_runtime_{false};
  double last_tolerance_actual_{0.0};
  bool last_tolerance_verified_{false};
  QDoubleSpinBox *velocity_scale_{nullptr};
  QDoubleSpinBox *acceleration_scale_{nullptr};
  QDoubleSpinBox *start_tolerance_{nullptr};
  QPushButton *tolerance_read_{nullptr};
  QPushButton *tolerance_apply_{nullptr};
  QLabel *tolerance_status_{nullptr};
  bool tolerance_pending_{false}, tolerance_setting_{false}, tolerance_loaded_{false};
  double requested_tolerance_{0};
  int64_t tolerance_request_id_{0};
  std::chrono::steady_clock::time_point tolerance_deadline_{}, next_tolerance_attempt_{};
  QPushButton *left_random_button_{nullptr};
  QPushButton *right_random_button_{nullptr};
  QPushButton *stop_button_{nullptr};
  QPushButton *left_settings_button_{nullptr};
  QPushButton *right_settings_button_{nullptr};
  QPushButton *reload_button_{nullptr};
  QWidget *left_targets_{nullptr};
  QWidget *right_targets_{nullptr};
  std::vector<Target> targets_;
  std::map<std::string, bool> checked_;
  std::mt19937 rng_{std::random_device{}()};
  bool model_ready_{false};
  bool model_loading_{false};
  std::chrono::steady_clock::time_point next_model_attempt_{};
  std::chrono::steady_clock::time_point model_deadline_{};
  std::chrono::steady_clock::time_point next_execution_stop_event_{};
  int64_t model_request_id_{0};
  Target current_target_;
  std::vector<QPushButton *> goal_buttons_;
  bool busy_{false};
  bool left_random_active_{false};
  bool right_random_active_{false};
  bool stop_all_requested_{false};
  bool stop_requested_{false};
  bool execute_cancel_requested_{false};
  bool current_random_{false};
  std::string last_scheduled_group_;
  std::map<std::string, std::string> last_random_key_;
  std::map<std::string, uint64_t> random_count_;
  std::string hardware_summary_{"unknown"};
};
} // namespace openarmx_moveit_goal_panel
