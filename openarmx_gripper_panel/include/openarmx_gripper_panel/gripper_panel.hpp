// Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International
//
// Copyright (c) 2026 Chengdu Changshu Robot Co., Ltd.
// https://www.openarmx.com
//
// This work is licensed under the Creative Commons Attribution-NonCommercial-ShareAlike
// 4.0 International License (CC BY-NC-SA 4.0).
//
// To view a copy of this license, visit:
// http://creativecommons.org/licenses/by-nc-sa/4.0/
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND.

#ifndef openarmx_gripper_panel__GRIPPER_PANEL_HPP_
#define openarmx_gripper_panel__GRIPPER_PANEL_HPP_

#include <cstdint>
#include <memory>
#include <string>

#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <openarmx_jog_interlock/channel.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rviz_common/panel.hpp>
#include <control_msgs/action/gripper_command.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <QWidget>
#include <QSlider>
#include <QPushButton>
#include <QLabel>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QGroupBox>
#include <QComboBox>
#include <QTimer>
#include <QToolButton>

namespace openarmx_gripper_panel
{

class GripperPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit GripperPanel(QWidget* parent = nullptr);
  virtual ~GripperPanel();

  virtual void onInitialize() override;
  virtual void load(const rviz_common::Config& config) override;
  virtual void save(rviz_common::Config config) const override;

private Q_SLOTS:
  void onCloseClicked();
  void onHalfClicked();
  void onOpenClicked();
  void onApplyClicked();
  void onSliderChanged(int value);
  void onGripperSelectionChanged(int index);

private:
  enum class BackendMode { None = 0, Action = 1, Topic = 2 };

  void createLayout();
  void applyLanguage();
  QString trUi(const char* zh, const char* en) const;
  void sendGripperCommand(const std::string& side, double position);
  void updatePresetButtons(int slider_mm);
  void updateConnectionStatus();
  void setStatusBanner(const QString& text, const QString& css);
  BackendMode detectSideMode(bool is_left) const;
  std::string getSelectedGripper() const;

  // ROS2 interfaces
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<openarmx_jog_interlock::Channel> hand_channels_[2];
  void releaseHands();
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  rclcpp_action::Client<control_msgs::action::GripperCommand>::SharedPtr left_gripper_client_;
  rclcpp_action::Client<control_msgs::action::GripperCommand>::SharedPtr right_gripper_client_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr left_topic_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr right_topic_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr left_fwd_topic_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr right_fwd_topic_pub_;
  QTimer* ros_timer_{nullptr};
  QTimer* status_timer_{nullptr};

  // UI components
  QLabel* title_label_{nullptr};
  QToolButton* lang_button_{nullptr};
  QGroupBox* selector_group_{nullptr};
  QLabel* selector_label_{nullptr};
  QGroupBox* control_group_{nullptr};
  QLabel* slider_label_{nullptr};
  QLabel* help_label_{nullptr};
  QComboBox* gripper_selector_{nullptr};
  QSlider* position_slider_{nullptr};
  QLabel* value_label_{nullptr};
  QLabel* status_label_{nullptr};

  QPushButton* close_btn_{nullptr};
  QPushButton* half_btn_{nullptr};
  QPushButton* open_btn_{nullptr};
  QPushButton* apply_btn_{nullptr};

  int last_connection_code_{-1};
  bool command_in_flight_{false};
  uint64_t command_generation_{0};
  bool english_{false};

  // Constants
  static constexpr double GRIPPER_CLOSED = 0.0;
  static constexpr double GRIPPER_OPEN = 0.044;
  static constexpr double GRIPPER_HALF = 0.022;
  static constexpr int SLIDER_MAX = 44;  // 0-44mm
};

}  // namespace openarmx_gripper_panel

#endif  // openarmx_gripper_panel__GRIPPER_PANEL_HPP_
