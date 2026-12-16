// Copyright (c) 2026 Chengdu Changshu Robot Co., Ltd.
// SPDX-License-Identifier: CC-BY-NC-SA-4.0
#include "openarmx_kp_kd_panel/mit_mode_monitor.hpp"
#include <QStringList>
#include <cmath>
#include <map>
#include <rclcpp/parameter_client.hpp>
#include <utility>
#include <vector>

namespace openarmx_kp_kd_panel {

struct MitModeMonitor::SharedBackend {
  using List = controller_manager_msgs::srv::ListControllers;
  using Clock = std::chrono::steady_clock;
  struct ModeSample {
    double mode{-1};
    Clock::time_point received{};
  };
  struct SideModes {
    ModeSample hardware, fpc, mit_jtc, mit_ctc, cart;
  };
  struct ModeStore {
    std::mutex mutex;
    std::map<std::string, SideModes> by_side;
  };

  rclcpp::Client<List>::SharedPtr manager;
  std::vector<rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr> subs;
  std::map<std::string, rclcpp::AsyncParametersClient::SharedPtr> cart_param_clients;
  std::map<std::string, std::shared_future<std::vector<rclcpp::Parameter>>> cart_param_futures;
  std::map<std::string, Clock::time_point> cart_param_requested;
  std::shared_ptr<ModeStore> store{std::make_shared<ModeStore>()};
  std::shared_future<List::Response::SharedPtr> pending;
  Clock::time_point requested{};
  List::Response::SharedPtr latest_response;
  Clock::time_point latest_response_time{};
  QString error_text;
  QString error_text_en;

  SharedBackend(const rclcpp::Node::SharedPtr &node, const std::string &prefix) {
    manager = node->create_client<List>(prefix + "/controller_manager/list_controllers");
    const auto store_ref = store;
    for (const std::string side : {"left", "right"}) {
      cart_param_clients[side] = std::make_shared<rclcpp::AsyncParametersClient>(
          node, prefix + "/" + side + "_cartesian_controller");
      subs.push_back(node->create_subscription<std_msgs::msg::Float64MultiArray>(
          prefix + "/openarmx_" + side + "_hardware_params/velocity_trace",
          rclcpp::SensorDataQoS(),
          [store_ref, side](std_msgs::msg::Float64MultiArray::SharedPtr m) {
            if (!m || m->data.size() < 19 || m->data[0] != 1.) return;
            std::lock_guard<std::mutex> lock(store_ref->mutex);
            auto &sample = store_ref->by_side[side].hardware;
            sample.mode = m->data[4];
            sample.received = Clock::now();
          }));
      subs.push_back(node->create_subscription<std_msgs::msg::Float64MultiArray>(
          prefix + "/" + side + "_forward_position_controller/state",
          rclcpp::SensorDataQoS(),
          [store_ref, side](std_msgs::msg::Float64MultiArray::SharedPtr m) {
            if (!m || m->data.size() < 59 || m->data[0] != 1.) return;
            std::lock_guard<std::mutex> lock(store_ref->mutex);
            auto &sample = store_ref->by_side[side].fpc;
            sample.mode = m->data[1];
            sample.received = Clock::now();
          }));
      subs.push_back(node->create_subscription<std_msgs::msg::Float64MultiArray>(
          prefix + "/" + side + "_mit_joint_trajectory_controller/state",
          rclcpp::SensorDataQoS(),
          [store_ref, side](std_msgs::msg::Float64MultiArray::SharedPtr m) {
            if (!m || m->data.size() < 59 || m->data[0] != 1.) return;
            std::lock_guard<std::mutex> lock(store_ref->mutex);
            auto &sample = store_ref->by_side[side].mit_jtc;
            sample.mode = m->data[1];
            sample.received = Clock::now();
          }));
      subs.push_back(node->create_subscription<std_msgs::msg::Float64MultiArray>(
          prefix + "/" + side + "_mit_cartesian_trajectory_controller/state",
          rclcpp::SensorDataQoS(),
          [store_ref, side](std_msgs::msg::Float64MultiArray::SharedPtr m) {
            if (!m || m->data.size() < 59 || m->data[0] != 1.) return;
            std::lock_guard<std::mutex> lock(store_ref->mutex);
            auto &sample = store_ref->by_side[side].mit_ctc;
            sample.mode = m->data[1];
            sample.received = Clock::now();
          }));
    }
  }

  void poll_cart_params(const Clock::time_point &now) {
    for (const std::string side : {"left", "right"}) {
      auto &fut = cart_param_futures[side];
      if (!fut.valid()) continue;
      if (fut.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        try {
          const auto params = fut.get();
          if (!params.empty() && params[0].get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
            const std::string mode_str = params[0].as_string();
            double parsed = -1.0;
            if (mode_str == "mit" || mode_str == "mit_pos" || mode_str == "mit_full") {
              parsed = 0.0;
            } else if (mode_str == "csp") {
              parsed = 1.0;
            } else if (mode_str == "speed" || mode_str == "vel") {
              parsed = 2.0;
            }
            if (parsed >= 0.0) {
              std::lock_guard<std::mutex> lock(store->mutex);
              auto &sample = store->by_side[side].cart;
              sample.mode = parsed;
              sample.received = now;
            }
          }
        } catch (const std::exception &) {
        }
        fut = {};
      } else if (now - cart_param_requested[side] > std::chrono::milliseconds(1500)) {
        fut = {};
      }
    }
  }

  void request_cart_mode_if_needed(const std::string &side, const Clock::time_point &now) {
    auto it = cart_param_clients.find(side);
    if (it == cart_param_clients.end() || !it->second || !it->second->service_is_ready()) {
      return;
    }
    auto &fut = cart_param_futures[side];
    if (fut.valid()) {
      return;
    }
    const auto &last_req = cart_param_requested[side];
    if (last_req != Clock::time_point{} && now - last_req < std::chrono::milliseconds(800)) {
      return;
    }
    fut = it->second->get_parameters({"control_mode"});
    cart_param_requested[side] = now;
  }

  void step(const Clock::time_point &now) {
    poll_cart_params(now);
    if (!manager || !manager->service_is_ready()) {
      if (pending.valid()) {
        manager->prune_pending_requests();
        pending = {};
      }
      latest_response.reset();
      error_text = "控制栈未连接：需要 active 的 MIT FPC 或 JTC，所有调参按钮已禁用。";
      error_text_en = "Control stack offline: active MIT FPC or JTC required; gain controls disabled.";
      return;
    }
    if (pending.valid()) {
      if (pending.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        latest_response = pending.get();
        latest_response_time = now;
        error_text.clear();
        error_text_en.clear();
        pending = {};
      } else if (now - requested > std::chrono::milliseconds(1200)) {
        manager->prune_pending_requests();
        pending = {};
        latest_response.reset();
        error_text = "活动控制器检查超时，所有调参按钮已禁用。";
        error_text_en = "Active controller check timed out; gain controls disabled.";
      }
      return;
    }
    if (!latest_response || now - latest_response_time >= std::chrono::milliseconds(80)) {
      pending = manager->async_send_request(std::make_shared<List::Request>()).share();
      requested = now;
      error_text.clear();
      error_text_en.clear();
    }
  }

  static std::shared_ptr<SharedBackend> acquire(const rclcpp::Node::SharedPtr &node,
                                                const std::string &prefix) {
    static std::mutex registry_mutex;
    static std::map<std::pair<rclcpp::Node *, std::string>, std::weak_ptr<SharedBackend>> registry;
    std::lock_guard<std::mutex> lock(registry_mutex);
    for (auto it = registry.begin(); it != registry.end();) {
      if (it->second.expired()) {
        it = registry.erase(it);
      } else {
        ++it;
      }
    }
    const auto key = std::make_pair(node.get(), prefix);
    if (auto existing = registry[key].lock()) {
      return existing;
    }
    auto created = std::make_shared<SharedBackend>(node, prefix);
    registry[key] = created;
    return created;
  }
};

MitModeMonitor::MitModeMonitor(QObject *parent) : QObject(parent) {
  timer_.setInterval(100);
  connect(&timer_, &QTimer::timeout, this, [this] { poll(); });
}

void MitModeMonitor::bind(const rclcpp::Node::SharedPtr &node, const std::string &ns,
                          std::vector<std::string> sides,
                          std::function<void(const MitAvailability &)> changed) {
  timer_.stop();
  backend_.reset();
  sides_ = std::move(sides);
  changed_ = std::move(changed);
  if (!node) {
    state_ = {};
    if (changed_) changed_(state_);
    return;
  }
  std::string prefix = ns;
  if (prefix == "/") prefix.clear();
  if (!prefix.empty() && prefix.front() != '/') prefix = "/" + prefix;
  while (!prefix.empty() && prefix.back() == '/') prefix.pop_back();
  backend_ = SharedBackend::acquire(node, prefix);
  state_ = {};
  if (changed_) changed_(state_);
  timer_.start();
}

void MitModeMonitor::publish(bool allowed, const QString &text, const QString &text_en) {
  if (state_.allowed == allowed && state_.text == text && state_.text_en == text_en) return;
  state_ = {allowed, text, text_en};
  if (changed_) changed_(state_);
}

void MitModeMonitor::poll() {
  if (!backend_) return;
  using Clock = SharedBackend::Clock;
  const auto now = Clock::now();
  backend_->step(now);
  if (!backend_->error_text.isEmpty()) {
    publish(false, backend_->error_text, backend_->error_text_en);
    return;
  }
  const auto response = backend_->latest_response;
  if (!response || now - backend_->latest_response_time > std::chrono::milliseconds(1500)) {
    return;
  }

  std::map<std::string, SharedBackend::SideModes> samples;
  {
    std::lock_guard<std::mutex> lock(backend_->store->mutex);
    samples = backend_->store->by_side;
  }

  QStringList details;
  QStringList details_en;
  bool all_ok = true;
  for (size_t i = 0; i < sides_.size(); ++i) {
    const auto &side = sides_[i];
    const auto prefix = QString::fromStdString(side);
    const controller_manager_msgs::msg::ControllerState *active = nullptr;
    for (const auto &c : response->controller) {
      if (c.state != "active") continue;
      if (c.name == side + "_forward_position_controller" ||
          c.name == side + "_forward_velocity_controller" ||
          c.name == side + "_cartesian_controller" ||
          c.name == side + "_mit_joint_trajectory_controller" ||
          c.name == side + "_mit_cartesian_trajectory_controller" ||
          c.name == side + "_joint_trajectory_controller" ||
          c.name == side + "_torque_guard_jtc" ||
          c.name == side + "_jtc_backend" ||
          c.name == side + "_cartesian_trajectory_controller") {
        if (active) {
          all_ok = false;
          details << prefix + "：多个关节控制器同时 active";
          details_en << prefix + ": multiple joint controllers active simultaneously";
        }
        active = &c;
      }
    }
    if (!active) {
      all_ok = false;
      details << prefix + "：FPC/JTC 未 active";
      details_en << prefix + ": FPC/JTC not active";
      continue;
    }
    const auto fresh = [now](const SharedBackend::ModeSample &s) {
      return s.received != Clock::time_point{} &&
             now - s.received <= std::chrono::milliseconds(700);
    };
    const bool fpc_active = active->name == side + "_forward_position_controller";
    const bool mit_jtc_active = active->name == side + "_mit_joint_trajectory_controller";
    const bool mit_ctc_active = active->name == side + "_mit_cartesian_trajectory_controller";
    const bool cart_active = active->name == side + "_cartesian_controller";
    const bool csp_only_active =
        active->name == side + "_torque_guard_jtc" ||
        active->name == side + "_jtc_backend" ||
        active->name == side + "_cartesian_trajectory_controller";
    const auto side_it = samples.find(side);
    const SharedBackend::SideModes empty_modes{};
    const auto &side_modes = (side_it != samples.end()) ? side_it->second : empty_modes;
    const auto &hardware = side_modes.hardware;
    const auto &active_fpc_sample =
        mit_jtc_active ? side_modes.mit_jtc
                       : (mit_ctc_active ? side_modes.mit_ctc : side_modes.fpc);
    const bool any_fpc_active = fpc_active || mit_jtc_active || mit_ctc_active;
    const auto &cart = side_modes.cart;
    if (cart_active && !fresh(hardware)) {
      backend_->request_cart_mode_if_needed(side, now);
    }
    const bool cart_fresh = cart.received != Clock::time_point{} &&
                            now - cart.received <= std::chrono::milliseconds(3000);
    // An inactive FPC may still publish diagnostics: never use it for JTC or Cartesian RT.
    const SharedBackend::ModeSample csp_inferred{1.0, now};
    const bool has_mode = fresh(hardware) || (any_fpc_active && fresh(active_fpc_sample)) ||
                          (cart_active && cart_fresh) || csp_only_active;
    const auto &sample = fresh(hardware)
                             ? hardware
                             : ((any_fpc_active && fresh(active_fpc_sample))
                                    ? active_fpc_sample
                                    : ((cart_active && cart_fresh) ? cart : csp_inferred));
    if (!has_mode ||
        !std::isfinite(sample.mode) ||
        (sample.mode != 0. && sample.mode != 1. && sample.mode != 2.)) {
      all_ok = false;
      details << prefix + "：电机模式未知或反馈过期";
      details_en << prefix + ": motor mode unknown or feedback stale";
      continue;
    }
    if (fresh(hardware) && any_fpc_active && fresh(active_fpc_sample) &&
        hardware.mode != active_fpc_sample.mode) {
      all_ok = false;
      details << prefix + "：硬件与 FPC 模式不一致，调参已禁用";
      details_en << prefix + ": hardware and FPC mode mismatch; tuning disabled";
      continue;
    }
    const QString mode = sample.mode < .5 ? "MIT" : sample.mode < 1.5 ? "CSP" : "Speed";
    details << prefix + "：" + QString::fromStdString(active->name) + " / " + mode;
    details_en << prefix + ": " + QString::fromStdString(active->name) + " / " + mode;
    if (sample.mode >= .5) all_ok = false;
  }
  publish(
      all_ok,
      details.join("；") + (all_ok
          ? "。MIT 增益调节可用。"
          : "。Kp/Kd 仅适用于 MIT；CSP/Speed 或未知模式下所有调参按钮已禁用。"),
      details_en.join("; ") + (all_ok
          ? ". MIT gain tuning enabled."
          : ". Kp/Kd applies only to MIT; disabled in CSP/Speed or unknown mode."));
}

}  // namespace openarmx_kp_kd_panel
