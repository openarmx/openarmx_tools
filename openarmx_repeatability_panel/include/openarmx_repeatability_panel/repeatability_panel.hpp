#pragma once

#include <QComboBox>
#include <QGroupBox>
#include <QLabel>
#include <QListWidget>
#include <QProgressBar>
#include <QPushButton>
#include <QSpinBox>
#include <QTableWidget>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>
#include <QWidget>
#include <atomic>
#include <chrono>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <deque>
#include <map>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rviz_common/panel.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <openarmx_interfaces/msg/torque_guard_status.hpp>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace openarmx_repeatability_panel {
class RepeatabilityPanel final : public rviz_common::Panel {
  Q_OBJECT
public:
  explicit RepeatabilityPanel(QWidget *parent = nullptr);
  ~RepeatabilityPanel() override;
  void onInitialize() override;
  void load(const rviz_common::Config &config) override;
  void save(rviz_common::Config config) const override;

private Q_SLOTS:
  void refreshState();
  void capturePose();
  void updatePoseFromCurrent();
  void renamePose();
  void deletePose();
  void moveToSelected();
  void addMoveStep();
  void addWaitStep();
  void editStep();
  void removeStep();
  void moveStepUp();
  void moveStepDown();
  void runSequence();
  void stopSequence();
  void openSettings();

private:
  friend class RepeatabilityPanelTestPeer;
  using FollowAction = control_msgs::action::FollowJointTrajectory;
  using GoalHandle = rclcpp_action::ClientGoalHandle<FollowAction>;
  struct Pose {
    std::string name;
    std::vector<double> positions;
  };
  struct Step {
    bool wait{false};
    std::string pose_name;
    double duration_s{1.0};
  };
  struct ArmConfig {
    std::string label, controller, prefix;
  };

  void processState(sensor_msgs::msg::JointState::ConstSharedPtr m);
  void flushPendingJointState();
  void processGuard(size_t arm, const openarmx_interfaces::msg::TorqueGuardStatus &status);
  bool guardBlocksMotion(size_t arm) const;
  bool enforceGuard(size_t arm, bool event_changed = false);
  void processDescription(const std::string &xml);
  void handleGoalResponse(GoalHandle::SharedPtr h);
  void handleResult(const GoalHandle::WrappedResult &r);
  void exportLog();
  void loadData();
  void saveData() const;
  void updatePoseList();
  void updateStepTable();
  void updateUiState();
  std::string selectedArmKey() const;
  const ArmConfig &selectedArm() const;
  bool currentPositions(std::vector<double> &positions,
                        QString *reason = nullptr) const;
  bool stateFresh(QString *reason = nullptr) const;
  bool stateStationary(QString *reason = nullptr) const;
  bool poseValid(const Pose &pose, QString *reason = nullptr) const;
  void sendPose(const Pose &pose, double duration_s, bool from_sequence);
  void runNextStep();
  void finishSequence(bool success, const QString &message);
  void appendLog(const Pose &pose, const std::vector<double> &actual,
                 const QString &result);
  void setStatus(const QString &text, bool error = false);
  void setStatusBilingual(const QString &zh, const QString &en, bool error = false);
  QString trUi(const QString &zh, const QString &en) const {
    return english_ ? en : zh;
  }
  QString selectedArmDisplayLabel() const;
  void applyLanguage();
  static std::vector<double>
  buildPositionVector(const std::vector<double> &start,
                      const std::vector<double> &target);

  rclcpp::Node::SharedPtr node_;
  std::array<rclcpp::Subscription<openarmx_interfaces::msg::TorqueGuardStatus>::SharedPtr,2> guard_subs_{};
  std::array<bool,2> guard_seen_{},guard_enabled_{},guard_blocked_{};
  std::array<uint64_t,2> guard_generation_{};
  std::array<uint64_t,2> guard_event_{};
  std::array<std::string,2> guard_instance_{};
  std::array<std::chrono::steady_clock::time_point,2> guard_receipt_{};
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_sub_;
  std::mutex pending_joint_mutex_;
  sensor_msgs::msg::JointState::ConstSharedPtr pending_joint_state_;
  std::chrono::steady_clock::time_point last_joint_gui_post_{};
  bool joint_gui_post_queued_{false};
  sensor_msgs::msg::JointState::ConstSharedPtr latest_joint_state_;
  std::chrono::steady_clock::time_point last_joint_receipt_{};
  struct Sample {
    std::chrono::steady_clock::time_point time;
    std::vector<double> q;
  };
  std::deque<Sample> history_[2];
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread executor_thread_;
  std::atomic<bool> closing_{false};
  QTimer *state_timer_{nullptr};
  QTimer *wait_timer_{nullptr};
  QLabel *arm_label_{nullptr};
  QComboBox *arm_combo_{nullptr};
  QToolButton *lang_button_{nullptr};
  QGroupBox *pose_group_{nullptr};
  QGroupBox *flow_group_{nullptr};
  QLabel *repeat_label_{nullptr};
  QLabel *state_label_{nullptr};
  QLabel *status_label_{nullptr};
  QListWidget *pose_list_{nullptr};
  QTableWidget *step_table_{nullptr};
  QSpinBox *repeat_spin_{nullptr};
  QProgressBar *progress_{nullptr};
  QPushButton *capture_button_{nullptr};
  QPushButton *rename_button_{nullptr};
  QPushButton *update_button_{nullptr};
  QPushButton *delete_button_{nullptr};
  QPushButton *move_button_{nullptr};
  QPushButton *add_move_button_{nullptr};
  QPushButton *add_wait_button_{nullptr};
  QPushButton *remove_step_button_{nullptr};
  QPushButton *up_button_{nullptr};
  QPushButton *down_button_{nullptr};
  QPushButton *run_button_{nullptr};
  QPushButton *stop_button_{nullptr};
  QPushButton *export_button_{nullptr};
  QPushButton *settings_button_{nullptr};
  bool english_{false};
  QString last_status_zh_;
  QString last_status_en_;
  bool last_status_error_{false};
  double default_duration_s_{5.0};
  double state_timeout_s_{1.0};
  double settling_s_{0.5};
  double velocity_limit_{1.0};
  double acceleration_limit_{1.0};
  std::vector<ArmConfig> arms_;
  std::vector<rclcpp_action::Client<FollowAction>::SharedPtr> action_clients_;
  std::vector<QWidget *> busy_controls_;
  std::vector<Pose> left_poses_, right_poses_;
  std::vector<Step> left_steps_, right_steps_;
  std::string config_path_, log_path_;
  std::map<std::string, std::pair<double, double>> joint_limits_;
  std::map<std::string, double> joint_velocity_limits_;
  bool robot_description_ready_{false};
  bool fake_only_test_{false};
  bool busy_{false};
  bool sequence_active_{false};
  bool cancel_requested_{false};
  bool active_goal_is_sequence_{false};
  bool goal_pending_{false};
  bool settle_timer_pending_{false};
  int active_arm_index_{-1};
  int active_repeat_count_{1};
  std::vector<Step> active_steps_;
  std::vector<Pose> active_poses_;
  std::size_t step_index_{0};
  int repetition_index_{0};
  Pose active_pose_;
  QString run_id_, start_stamp_;
  double active_duration_s_{0};
  size_t completed_motions_{0};
  std::chrono::steady_clock::time_point active_start_time_{};
  GoalHandle::SharedPtr goal_handle_;
  rclcpp_action::Client<FollowAction>::SharedPtr active_client_;
};
} // namespace openarmx_repeatability_panel
