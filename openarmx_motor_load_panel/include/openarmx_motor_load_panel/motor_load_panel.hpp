#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include <QLabel>
#include <QDialog>
#include <QGroupBox>
#include <QLineEdit>
#include <QPushButton>
#include <QToolButton>
#include <QTimer>
#include <QWidget>

#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <openarmx_interfaces/msg/torque_guard_status.hpp>
#include <openarmx_interfaces/srv/recover_motor.hpp>

namespace openarmx_motor_load_panel {

class TorqueBar final : public QWidget
{
  Q_OBJECT

public:
  explicit TorqueBar(QWidget * parent = nullptr);
  void setTorque(double torque, double rated, double peak, bool valid, bool stale);
  void setEnglish(bool english);
  void resetPeak();
  double peakObserved() const {return peak_observed_;}

protected:
  void paintEvent(QPaintEvent * event) override;

private:
  double torque_{0.0};
  double rated_{1.0};
  double peak_{1.0};
  double peak_observed_{0.0};
  bool valid_{false};
  bool stale_{true};
  bool english_{false};
};

class MotorLoadPanel final : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit MotorLoadPanel(QWidget * parent = nullptr);
  ~MotorLoadPanel() override;

  void onInitialize() override;
  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;

private Q_SLOTS:
  void applyTopics();
  void resetPeaks();
  void refreshStatus();
  void recoverMotor(bool left, std::size_t joint);
  void rearmControl(bool left);

private:
  friend struct MotorLoadPanelTestPeer;
  static constexpr std::size_t kMotorCount = 8;
  static constexpr std::size_t kArmCount = 2;

  void setupUi();
  void applyLanguage();
  QString trUi(const QString & zh, const QString & en) const { return english_ ? en : zh; }
  void openTopicsDialog();
  void subscribe();
  void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr message);
  void motorTorqueCallback(bool left, const std_msgs::msg::Float64MultiArray::SharedPtr message);
  void motorTemperatureCallback(bool left, const std_msgs::msg::Float64MultiArray::SharedPtr message);
  void safetyAlertCallback(bool left, const std_msgs::msg::String::SharedPtr message);
  void setTorque(bool left, std::size_t joint, double torque, bool valid);
  void motorHealthCallback(bool left, const std_msgs::msg::Float64MultiArray::SharedPtr message);
  void motorTraceCallback(bool left, const std_msgs::msg::Float64MultiArray::SharedPtr message);
  void gripperTelemetryCallback(bool left, const std_msgs::msg::Float64MultiArray::SharedPtr message);
  void gripperHealthCallback(bool left, const std_msgs::msg::Float64MultiArray::SharedPtr message);
  rclcpp::Client<openarmx_interfaces::srv::RecoverMotor>::SharedPtr recoverClientForMotor(
    std::size_t arm, std::size_t joint) const;
  void sendRecoverMotorRequest(bool left, std::size_t joint);
  void updateMotorHealth();
  void updateBars();
  void updateGuardStatus();
  void queryControllerOccupancy();
  void updateControllerStatusLabels();
  void updateValueLabelStyle(std::size_t idx);
  void scheduleCoalescedHealthUpdate();
  std::array<QLabel*,2> guard_labels_{};
  std::array<QLabel*,2> pause_labels_{};
  std::array<QLabel*,2> controller_status_labels_{};
  std::array<QString,2> last_pause_text_{};
  std::array<QString,2> pause_first_cause_{};
  std::array<QString,2> pause_group_id_{};
  std::array<uint64_t,2> pause_fault_epoch_{};
  std::array<bool,2> pause_hw_rearming_{};
  std::array<bool,2> pause_group_ready_{};
  std::array<QString,2> pause_restore_target_{};
  std::array<int,2> pause_fault_joint_{{-1, -1}};
  std::array<bool,2> pause_has_inhibited_field_{};
  std::array<std::array<bool,8>,2> pause_inhibited_{};
  std::array<bool,2> pause_transport_failed_{};
  std::array<bool,16> recovered_in_pause_{};
  rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedPtr list_controllers_client_;
  bool list_controllers_in_flight_{false};
  std::chrono::steady_clock::time_point last_controller_poll_{};
  std::chrono::steady_clock::time_point last_controller_response_{};
  std::array<QStringList, 2> active_arm_controllers_{};
  std::array<openarmx_interfaces::msg::TorqueGuardStatus,2> guard_status_;
  std::array<bool,2> guard_invalid_{};
  std::array<std::chrono::steady_clock::time_point,2> last_guard_{};
  std::array<rclcpp::Subscription<openarmx_interfaces::msg::TorqueGuardStatus>::SharedPtr,2> guard_subscriptions_{};
  std::array<QLabel *, 16> motor_health_labels_{};
  std::array<QLabel *, 16> observed_peak_labels_{};
  std::array<std::array<QWidget *, 7>, 16> motor_row_widgets_{};
  std::array<bool, 16> row_problem_{};
  std::array<bool, 16> value_guard_highlight_{};
  std::array<QPushButton *, 16> recover_buttons_{};
  std::array<bool, 16> recover_pending_{};
  std::array<uint64_t, 16> recover_generation_{};
  std::array<std::chrono::steady_clock::time_point, 16> recover_started_{};
  std::array<QPushButton *, 2> rearm_buttons_{};
  std::array<bool, 2> rearm_pending_{};
  uint64_t rearm_generation_{0};
  std::array<std::chrono::steady_clock::time_point, 2> rearm_started_{};
  std::chrono::steady_clock::time_point rearm_batch_started_{};
  std::chrono::steady_clock::time_point transient_status_until_{};
  bool bars_dirty_{true};
  bool health_dirty_{true};
  std::array<QLabel *, 2> health_summary_labels_{};
  std::array<int, 16> motor_patterns_{};
  std::array<uint32_t, 16> motor_faults_{};
  std::array<double, 16> motor_feedback_age_ms_{};
  std::array<bool, 16> motor_present_{};
  std::array<bool, 16> motor_observed_{};
  std::array<bool, 2> health_expected_active_{};
  std::array<bool, 2> health_received_{};
  std::array<std::chrono::steady_clock::time_point, 2> last_safety_{};
  std::array<std::chrono::steady_clock::time_point, 2> last_health_{};
  std::array<std::chrono::steady_clock::time_point, 2> last_new_health_{};
  std::array<rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr, 2> health_subscriptions_;
  std::array<rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr, 2> trace_subscriptions_;
  std::array<rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr, 2> gripper_telemetry_subscriptions_;
  std::array<rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr, 2> gripper_health_subscriptions_;
  std::array<rclcpp::Client<openarmx_interfaces::srv::RecoverMotor>::SharedPtr, 2> recover_clients_{};
  std::array<rclcpp::Client<openarmx_interfaces::srv::RecoverMotor>::SharedPtr, 2> gripper_recover_clients_{};
  std::array<bool, 2> gripper_telemetry_received_{};
  std::array<bool, 2> gripper_expected_active_{};
  std::array<int, 2> gripper_control_mode_{};
  std::array<std::chrono::steady_clock::time_point, 2> last_gripper_telemetry_{};
  std::array<bool, 2> arm_joints_seen_in_js_{};
  std::array<bool, 2> gripper_joint_seen_in_js_{};
  void updateSourceStatus();

  QLineEdit * joint_topic_edit_{nullptr};
  QLineEdit * left_motor_topic_edit_{nullptr};
  QLineEdit * right_motor_topic_edit_{nullptr};
  QLineEdit * left_temperature_topic_edit_{nullptr};
  QLineEdit * right_temperature_topic_edit_{nullptr};
  QLabel * title_label_{nullptr};
  QToolButton * lang_button_{nullptr};
  QDialog * topics_dialog_{nullptr};
  QGroupBox * topics_group_{nullptr};
  std::array<QLabel *, 5> topics_form_labels_{};
  QPushButton * topics_ok_button_{nullptr};
  QPushButton * topics_cancel_button_{nullptr};
  QToolButton * settings_button_{nullptr};
  QPushButton * reset_peaks_button_{nullptr};
  std::array<QGroupBox *, 2> arm_groups_{};
  std::array<std::array<QLabel *, 7>, 2> table_headers_{};
  std::array<QLabel *, 2> gripper_name_labels_{};
  bool english_{false};
  std::array<QString, 2> last_safety_raw_{};
  QLabel * status_label_{nullptr};
  QLabel * legend_label_{nullptr};
  QLabel * left_source_label_{nullptr};
  QLabel * right_source_label_{nullptr};
  QLabel * left_fault_label_{nullptr};
  QLabel * right_fault_label_{nullptr};
  QTimer * spin_timer_{nullptr};
  QTimer * ui_timer_{nullptr};
  QTimer * health_coalesce_timer_{nullptr};
  std::array<TorqueBar *, kMotorCount> left_bars_{};
  std::array<TorqueBar *, kMotorCount> right_bars_{};
  std::array<QLabel *, kMotorCount> left_value_labels_{};
  std::array<QLabel *, kMotorCount> right_value_labels_{};
  std::array<QLabel *, kMotorCount> left_temperature_labels_{};
  std::array<QLabel *, kMotorCount> right_temperature_labels_{};

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_subscription_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr left_motor_subscription_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr right_motor_subscription_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr left_temperature_subscription_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr right_temperature_subscription_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr left_safety_subscription_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr right_safety_subscription_;

  std::string joint_topic_{"joint_states"};
  std::string left_motor_topic_{"openarmx_left_hardware_params/motor_torque"};
  std::string right_motor_topic_{"openarmx_right_hardware_params/motor_torque"};
  std::string left_temperature_topic_{"openarmx_left_hardware_params/motor_temperature"};
  std::string right_temperature_topic_{"openarmx_right_hardware_params/motor_temperature"};
  std::string left_safety_topic_{"openarmx_left_hardware_params/safety_alert"};
  std::string right_safety_topic_{"openarmx_right_hardware_params/safety_alert"};
  std::array<double, kArmCount * kMotorCount> torque_{};
  std::array<bool, kArmCount * kMotorCount> torque_valid_{};
  std::array<double, kArmCount * kMotorCount> temperature_{};
  std::array<bool, kArmCount * kMotorCount> temperature_valid_{};
  std::array<bool, kArmCount> telemetry_valid_{};
  std::array<bool, kArmCount> temperature_telemetry_valid_{};
  std::array<std::chrono::steady_clock::time_point, kArmCount> last_telemetry_{};
  std::array<std::chrono::steady_clock::time_point, kArmCount> last_temperature_telemetry_{};
  std::chrono::steady_clock::time_point last_joint_state_{};
};

}  // namespace openarmx_motor_load_panel
