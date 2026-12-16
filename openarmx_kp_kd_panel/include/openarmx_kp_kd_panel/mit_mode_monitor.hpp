// Copyright (c) 2026 Chengdu Changshu Robot Co., Ltd.
// SPDX-License-Identifier: CC-BY-NC-SA-4.0
#pragma once
#include <QTimer>
#include <QString>
#include <functional>
#include <memory>
#include <string>
#include <vector>
#include <chrono>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
namespace openarmx_kp_kd_panel {
struct MitAvailability {
  bool allowed{false};
  QString text{"正在检查活动控制器和电机模式，调参已禁用。"};
  QString text_en{"Checking active controllers and motor modes; gain tuning disabled."};
  QString displayText(bool english) const { return english ? text_en : text; }
};
class MitModeMonitor : public QObject {
public:
  explicit MitModeMonitor(QObject *parent = nullptr);
  void bind(const rclcpp::Node::SharedPtr &node, const std::string &ns,
            std::vector<std::string> sides, std::function<void(const MitAvailability &)> changed);
  bool allowed() const { return state_.allowed; }
  const MitAvailability & state() const { return state_; }
private:
  struct SharedBackend;
  void poll();
  void publish(bool allowed, const QString &text, const QString &text_en);
  std::shared_ptr<SharedBackend> backend_;
  QTimer timer_;
  std::vector<std::string> sides_;
  std::function<void(const MitAvailability &)> changed_;
  MitAvailability state_;
};
}  // namespace openarmx_kp_kd_panel
