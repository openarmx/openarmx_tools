#ifndef OPENARMX_CARTESIAN_JOG_PANEL__CARTESIAN_JOG_PANEL_HPP_
#define OPENARMX_CARTESIAN_JOG_PANEL__CARTESIAN_JOG_PANEL_HPP_

#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QGridLayout>
#include <QGroupBox>
#include <QHideEvent>
#include <QLabel>
#include <QPushButton>
#include <QShowEvent>
#include <QSlider>
#include <QTimer>
#include <QToolButton>

#include <array>
#include <atomic>
#include <chrono>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <openarmx_jog_interlock/channel.hpp>
#include <rviz_common/panel.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>

namespace rviz_common
{
class Display;
}

namespace openarmx_cartesian_jog_panel
{

class CartesianJogPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit CartesianJogPanel(QWidget * parent = nullptr);
  ~CartesianJogPanel() override;

  void onInitialize() override;
  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;

protected:
  void showEvent(QShowEvent * event) override;
  void hideEvent(QHideEvent * event) override;

private Q_SLOTS:
  void onArmChanged(int index);
  void onBaseFrameChanged(const QString & text);
  void onToolFrameChanged(const QString & text);
  void onReferenceModeChanged(int index);
  void onLinearSpeedChanged(int value);
  void onAngularSpeedChanged(int value);

private:
  enum Axis : std::size_t { X = 0, Y, Z, Roll, Pitch, Yaw, AxisCount };
  enum class BackendState { Unavailable, StandbyMux, Active };

  void createLayout();
  void applyLanguage();
  QString trUi(const char * zh, const char * en) const;
  QPushButton * makeHoldButton(const QString & text, Axis axis, double sign);
  void setHeld(Axis axis, double sign, bool held);
  void clearHeld();
  void stopMotion();
  void updateJogButtonStyles();
  void publishTargetPose();
  void rosJogTick();
  void discoverCartesianController();
  void bindCartesianController(const std::string & controller_name, BackendState state);
  void updateTfDisplay();
  void openSettingsDialog();
  void syncMarkerConfig();
  void publishFrameMarkers();
  void ensureMarkerDisplay();
  void updateControlAvailability();
  void showBusy(openarmx_jog_interlock::Source source);
  void onCurrentPose(int side, const geometry_msgs::msg::PoseStamped::SharedPtr message);
  void onDiagnostics(const std_msgs::msg::Float64MultiArray::SharedPtr message);
  void refreshConnectionStatusText();
  void setStatus(const QString & text, bool error = false);
  std::string selectedArm() const;
  std::string selectedToolFrame() const;
  std::string selectedBaseFrame() const;
  bool anyHeld() const;
  void integrateDesiredPose(double dt);

  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
  std::unique_ptr<openarmx_jog_interlock::Channel> channels_[2];
  bool busy_shown_{false};
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr diagnostics_subscription_;
  rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedPtr list_controllers_client_;
  rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedFuture list_controllers_future_;
  std::map<std::string, std::string> controller_states_;
  bool cm_state_valid_{false};
  int rt_blocked_ticks_{0};

  struct ControllerPoseSample
  {
    tf2::Transform pose{tf2::Transform::getIdentity()};
    std::string frame_id{"openarmx_body_link0"};
    std::chrono::steady_clock::time_point arrival{};
    bool valid{false};
  };

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Node::SharedPtr tf_node_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr tf_executor_;
  std::array<rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr, 2> current_pose_subs_{};
  std::array<ControllerPoseSample, 2> ctrl_current_poses_{};
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_publisher_;
  rclcpp::TimerBase::SharedPtr marker_timer_;
  rclcpp::TimerBase::SharedPtr ros_jog_timer_;
  std::thread tf_thread_;
  QTimer * ros_timer_{nullptr};

  QLabel * title_label_{nullptr};
  QToolButton * lang_button_{nullptr};
  QGroupBox * frame_group_{nullptr};
  QLabel * arm_row_label_{nullptr};
  QLabel * base_frame_row_label_{nullptr};
  QLabel * tool_frame_row_label_{nullptr};
  QLabel * ref_mode_row_label_{nullptr};
  QGroupBox * jog_group_{nullptr};
  std::array<QLabel *, AxisCount> axis_labels_{};
  QLabel * linear_speed_title_label_{nullptr};
  QLabel * angular_speed_title_label_{nullptr};
  QGroupBox * state_group_{nullptr};
  QPushButton * settings_close_button_{nullptr};
  QComboBox * arm_selector_{nullptr};
  QComboBox * base_frame_selector_{nullptr};
  QComboBox * tool_frame_selector_{nullptr};
  QComboBox * reference_mode_selector_{nullptr};
  QToolButton * settings_button_{nullptr};
  QDialog * settings_dialog_{nullptr};
  bool english_{false};
  QCheckBox * show_base_frame_check_{nullptr};
  QCheckBox * show_tool_frame_check_{nullptr};
  QCheckBox * highlight_reference_check_{nullptr};
  QCheckBox * show_axis_labels_check_{nullptr};
  std::array<QPushButton *, AxisCount * 2> jog_buttons_{};
  QSlider * linear_speed_slider_{nullptr};
  QSlider * angular_speed_slider_{nullptr};
  QLabel * linear_speed_label_{nullptr};
  QLabel * angular_speed_label_{nullptr};
  QLabel * xyz_label_{nullptr};
  QLabel * rpy_label_{nullptr};
  QLabel * tf_status_label_{nullptr};
  QLabel * status_label_{nullptr};

  std::array<double, AxisCount> held_{};
  std::mutex jog_mutex_;
  std::string active_controller_;
  BackendState backend_state_{BackendState::Unavailable};
  bool other_arm_available_{false};
  tf2::Transform rt_tool_to_tip_{tf2::Transform::getIdentity()};
  tf2::Transform rt_ctrl_base_to_sel_base_{tf2::Transform::getIdentity()};
  std::string rt_controller_base_frame_{"openarmx_body_link0"};
  int jog_side_{0};
  bool jog_tool_mode_{false};
  bool session_active_{false};
  bool nonconverged_stop_{false};
  bool blocked_direction_valid_{false};
  int blocked_side_{-1};
  std::size_t blocked_axis_{0};
  double blocked_sign_{0.0};
  tf2::Vector3 blocked_origin_{0.0, 0.0, 0.0};
  bool tf_available_{false};
  bool updating_selectors_{false};
  bool last_tf_error_{false};
  bool show_base_frame_{true};
  bool show_tool_frame_{true};
  bool highlight_reference_{true};
  bool show_axis_labels_{true};
  bool latest_tf_available_{false};
  bool reference_update_pending_{false};
  tf2::Transform latest_tf_;
  tf2::Transform desired_pose_;
  std::mutex tf_mutex_;
  std::string marker_base_frame_;
  std::string marker_tool_frame_;
  bool marker_show_base_frame_{true};
  bool marker_show_tool_frame_{true};
  bool marker_highlight_reference_{true};
  bool marker_show_axis_labels_{true};
  bool marker_tool_reference_{false};
  std::string published_marker_config_;
  std::atomic<bool> panel_visible_{false};
  bool markers_active_{false};
  rviz_common::Display * marker_display_{nullptr};
  int linear_speed_tenth_mm_s_{20};
  int angular_speed_tenth_deg_s_{20};
  std::chrono::steady_clock::time_point last_tick_;
  std::chrono::steady_clock::time_point next_discovery_time_{};
};

}  // namespace openarmx_cartesian_jog_panel

#endif
