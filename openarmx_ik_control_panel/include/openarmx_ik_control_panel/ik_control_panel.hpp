// Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International
//
// Copyright (c) 2026 Chengdu Changshu Robot Co., Ltd.
// https://www.openarmx.com
//
// This work is licensed under the Creative Commons Attribution-NonCommercial-ShareAlike
// 4.0 International License (CC BY-NC-SA 4.0).

#ifndef OPENARMX_IK_CONTROL_PANEL__IK_CONTROL_PANEL_HPP_
#define OPENARMX_IK_CONTROL_PANEL__IK_CONTROL_PANEL_HPP_

#include <memory>

#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <std_msgs/msg/bool.hpp>

#include <QLabel>
#include <QPushButton>
#include <QTimer>
#include <QToolButton>
#include <QWidget>

namespace openarmx_ik_control_panel
{

class IkControlPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit IkControlPanel(QWidget * parent = nullptr);
  ~IkControlPanel() override;

  void onInitialize() override;
  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;

private Q_SLOTS:
  void onToggleClicked();

private:
  void createLayout();
  void publishState();
  void setEnabledState(bool enabled);
  void updateUi();
  void applyLanguage();
  QString trUi(const char * zh, const char * en) const;

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr enable_pub_;
  QTimer * ros_timer_{nullptr};

  QLabel * title_label_{nullptr};
  QToolButton * lang_button_{nullptr};
  QPushButton * toggle_button_{nullptr};
  QLabel * indicator_label_{nullptr};
  QLabel * status_label_{nullptr};

  bool ik_enabled_{false};
  bool english_{false};
};

}  // namespace openarmx_ik_control_panel

#endif  // OPENARMX_IK_CONTROL_PANEL__IK_CONTROL_PANEL_HPP_
