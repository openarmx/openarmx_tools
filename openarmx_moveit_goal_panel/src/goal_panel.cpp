#include "openarmx_moveit_goal_panel/goal_panel.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>

#include <QCheckBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QMessageBox>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QVBoxLayout>
#include <QXmlStreamReader>
#include <moveit_msgs/msg/constraints.hpp>
#include <moveit_msgs/msg/joint_constraint.hpp>
#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace openarmx_moveit_goal_panel {
namespace {
constexpr double kRadiansPerDegree = 0.017453292519943295;
constexpr const char *kStartTolerance = "trajectory_execution.allowed_start_tolerance";

constexpr const char *kPanelButtonQss =
    "QPushButton { padding: 4px 8px; border: 1px solid #cbd5e1; border-radius: 4px; "
    "background-color: #f8fafc; color: #1e293b; }"
    "QPushButton:hover { background-color: #e2e8f0; border-color: #94a3b8; }"
    "QPushButton:pressed { background-color: #cbd5e1; border-color: #64748b; }"
    "QPushButton:disabled { background-color: #e5e7eb; color: #9ca3af; border-color: #d1d5db; }";

constexpr const char *kStopButtonQss =
    "QPushButton { background-color: #b91c1c; color: white; font-weight: bold; "
    "padding: 8px; border-radius: 4px; border: 1px solid #7f1d1d; }"
    "QPushButton:hover { background-color: #991b1b; }"
    "QPushButton:pressed { background-color: #7f1d1d; }"
    "QPushButton:disabled { background-color: #d1d5db; color: #6b7280; border-color: #cbd5e1; }";

constexpr const char *kActiveGoalQss =
    "QPushButton, QPushButton:disabled { background-color: #dbeafe; color: #1d4ed8; "
    "border: 2px solid #2563eb; border-radius: 4px; font-weight: bold; padding: 4px 8px; }";

constexpr const char *kActiveRandomQss =
    "QPushButton { background-color: #fef3c7; color: #92400e; border: 2px solid #f59e0b; "
    "border-radius: 4px; font-weight: bold; padding: 4px 8px; }"
    "QPushButton:hover { background-color: #fde68a; border-color: #d97706; }"
    "QPushButton:pressed { background-color: #fcd34d; border-color: #b45309; }"
    "QPushButton:disabled { background-color: #e5e7eb; color: #9ca3af; border: 1px solid #d1d5db; font-weight: normal; }";

void setStyleSheetIfChanged(QWidget *widget, const QString &css) {
  if (widget && widget->styleSheet() != css) {
    widget->setStyleSheet(css);
  }
}

constexpr const char *kLangButtonQss =
    "QToolButton { padding: 2px 7px; border: 1px solid #cbd5e1; border-radius: 4px; "
    "background-color: #f8fafc; color: #334155; font-size: 11px; font-weight: 600; }"
    "QToolButton:hover { background-color: #e2e8f0; border-color: #94a3b8; }"
    "QToolButton:checked { background-color: #dbeafe; color: #1d4ed8; border-color: #93c5fd; }"
    "QToolButton:checked:hover { background-color: #bfdbfe; border-color: #60a5fa; }";

void setTextIfChanged(QLabel *label, const QString &text) {
  if (label && label->text() != text) {
    label->setText(text);
  }
}

void setButtonTextIfChanged(QPushButton *button, const QString &text) {
  if (button && button->text() != text) {
    button->setText(text);
  }
}
} // namespace
QString GoalPanel::trUi(const char *zh, const char *en) const {
  return english_ ? QString::fromUtf8(en) : QString::fromUtf8(zh);
}
QString GoalPanel::executionErrorText(int error) const {
  using E = moveit_msgs::msg::MoveItErrorCodes;
  if (error == E::CONTROL_FAILED)
    return trUi(
        "执行失败：CONTROL_FAILED (-4)。请查 MoveGroup/控制器日志：可能是终点或路径容差、轨迹越界等；此码不能确定为起点误差。",
        "Execution failed: CONTROL_FAILED (-4). Check MoveGroup/controller logs for goal/path tolerance or limit issues.");
  if (error == E::TIMED_OUT)
    return trUi(
        "执行失败：TIMED_OUT (-6)，请检查执行时限和实际跟踪速度。",
        "Execution failed: TIMED_OUT (-6). Check execution timeout and tracking speed.");
  if (error == E::START_STATE_INVALID)
    return trUi(
        "执行失败：START_STATE_INVALID (-26)，请检查起点状态。",
        "Execution failed: START_STATE_INVALID (-26). Check start state.");
  return trUi(
             "执行失败：MoveIt error=%1；详细原因见 MoveGroup/控制器日志。",
             "Execution failed: MoveIt error=%1; see MoveGroup/controller logs for details.")
      .arg(error);
}
GoalPanel::GoalPanel(QWidget *parent) : rviz_common::Panel(parent) {
  setStyleSheet(QString::fromUtf8(kPanelButtonQss));
  auto *root = new QVBoxLayout(this);
  root->setContentsMargins(6, 6, 6, 6);
  root->setSpacing(6);
  auto *header = new QHBoxLayout();
  header->setSpacing(6);
  title_label_ = new QLabel(this);
  title_label_->setWordWrap(true);
  header->addWidget(title_label_, 1);
  lang_button_ = new QToolButton(this);
  lang_button_->setObjectName("lang_toggle_button");
  lang_button_->setText("CN/EN");
  lang_button_->setCheckable(true);
  lang_button_->setChecked(english_);
  lang_button_->setFixedHeight(24);
  lang_button_->setMinimumWidth(48);
  lang_button_->setCursor(Qt::PointingHandCursor);
  lang_button_->setStyleSheet(QString::fromUtf8(kLangButtonQss));
  header->addWidget(lang_button_);
  root->addLayout(header);
  model_status_ = new QLabel(this);
  model_status_->setWordWrap(true);
  root->addWidget(model_status_);
  auto *scales = new QHBoxLayout();
  scales->setSpacing(6);
  velocity_scale_ = new QDoubleSpinBox(this);
  velocity_scale_->setMinimumWidth(0);
  velocity_scale_->setRange(.01, 1.);
  velocity_scale_->setSingleStep(.05);
  velocity_scale_->setValue(.10);
  acceleration_scale_ = new QDoubleSpinBox(this);
  acceleration_scale_->setMinimumWidth(0);
  acceleration_scale_->setRange(.01, 1.);
  acceleration_scale_->setSingleStep(.05);
  acceleration_scale_->setValue(.10);
  scales->addWidget(velocity_scale_, 1);
  scales->addWidget(acceleration_scale_, 1);
  root->addLayout(scales);
  auto *tolerance_row = new QHBoxLayout();
  tolerance_row->setSpacing(4);
  start_tolerance_ = new QDoubleSpinBox(this);
  start_tolerance_->setObjectName("start_tolerance_degrees");
  start_tolerance_->setMinimumWidth(0);
  start_tolerance_->setDecimals(3);
  start_tolerance_->setRange(.01, 5.);
  start_tolerance_->setSingleStep(.1);
  start_tolerance_->setValue(.02 / kRadiansPerDegree);
  start_tolerance_->setSuffix(QStringLiteral(" °"));
  tolerance_read_ = new QPushButton(this);
  tolerance_apply_ = new QPushButton(this);
  tolerance_read_->setObjectName("read_start_tolerance");
  tolerance_apply_->setObjectName("apply_start_tolerance");
  tolerance_row->addWidget(start_tolerance_, 1);
  tolerance_row->addWidget(tolerance_read_);
  tolerance_row->addWidget(tolerance_apply_);
  root->addLayout(tolerance_row);
  tolerance_status_ = new QLabel(this);
  tolerance_status_->setObjectName("start_tolerance_status");
  tolerance_status_->setWordWrap(true);
  root->addWidget(tolerance_status_);
  connect(tolerance_read_, &QPushButton::clicked, this, [this]() { readStartTolerance(); });
  connect(tolerance_apply_, &QPushButton::clicked, this, &GoalPanel::applyStartTolerance);
  connect(start_tolerance_, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [this]() {
    tolerance_has_runtime_ = true;
    setTextIfChanged(tolerance_status_, trUi(
        "已编辑，尚未应用；当前有效值请点读取。",
        "Edited, not yet applied; click Read to check current active value."));
  });
  left_box_ = new QGroupBox(this);
  auto *ll = new QVBoxLayout(left_box_);
  ll->setContentsMargins(4, 6, 4, 6);
  left_targets_ = new QWidget(left_box_);
  ll->addWidget(left_targets_);
  right_box_ = new QGroupBox(this);
  auto *rl = new QVBoxLayout(right_box_);
  rl->setContentsMargins(4, 6, 4, 6);
  right_targets_ = new QWidget(right_box_);
  rl->addWidget(right_targets_);
  auto *scroll = new QScrollArea(this);
  scroll->setWidgetResizable(true);
  scroll->setFrameShape(QFrame::NoFrame);
  scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAsNeeded);
  auto *content = new QWidget(scroll);
  auto *sides = new QHBoxLayout(content);
  sides->setContentsMargins(2, 2, 2, 2);
  sides->setSpacing(6);
  sides->addWidget(left_box_, 1);
  sides->addWidget(right_box_, 1);
  scroll->setWidget(content);
  root->addWidget(scroll, 1);
  task_controls_box_ = new QGroupBox(this);
  auto *task_layout = new QHBoxLayout(task_controls_box_);
  task_layout->setContentsMargins(6, 6, 6, 6);
  stop_button_ = new QPushButton(task_controls_box_);
  stop_button_->setStyleSheet(QString::fromUtf8(kStopButtonQss));
  stop_button_->setEnabled(false);
  task_layout->addWidget(stop_button_);
  root->addWidget(task_controls_box_);
  random_box_ = new QGroupBox(this);
  auto *random_layout = new QGridLayout(random_box_);
  random_layout->setContentsMargins(6, 6, 6, 6);
  random_layout->setSpacing(6);
  random_layout->setColumnStretch(0, 1);
  left_random_button_ = new QPushButton(random_box_);
  left_random_button_->setObjectName("random_start/left_arm");
  left_settings_button_ = new QPushButton(random_box_);
  left_settings_button_->setObjectName("random_settings/left_arm");
  right_random_button_ = new QPushButton(random_box_);
  right_random_button_->setObjectName("random_start/right_arm");
  right_settings_button_ = new QPushButton(random_box_);
  right_settings_button_->setObjectName("random_settings/right_arm");
  random_layout->addWidget(left_random_button_, 0, 0);
  random_layout->addWidget(left_settings_button_, 0, 1);
  random_layout->addWidget(right_random_button_, 1, 0);
  random_layout->addWidget(right_settings_button_, 1, 1);
  root->addWidget(random_box_);
  auto *reload = new QPushButton(this);
  reload_button_ = reload;
  root->addWidget(reload);
  status_ = new QLabel(this);
  status_->setWordWrap(true);
  status_->setStyleSheet("padding:6px;background:#f3f4f6;");
  root->addWidget(status_);
  warning_label_ = new QLabel(this);
  warning_label_->setWordWrap(true);
  warning_label_->setStyleSheet("color:#991b1b;font-weight:bold;");
  root->addWidget(warning_label_);
  spin_timer_ = new QTimer(this);
  spin_timer_->setInterval(33);
  connect(spin_timer_, &QTimer::timeout, this, &GoalPanel::refresh);
  spin_timer_->start();
  next_random_timer_ = new QTimer(this);
  next_random_timer_->setSingleShot(true);
  next_random_timer_->setInterval(600);
  connect(next_random_timer_, &QTimer::timeout, this, [this]() {
    scheduleRandomSelection();
  });
  connect(left_settings_button_, &QPushButton::clicked, this,
          [this]() { openRandomSettings("left_arm"); });
  connect(right_settings_button_, &QPushButton::clicked, this,
          [this]() { openRandomSettings("right_arm"); });
  connect(left_random_button_, &QPushButton::clicked, this,
          [this]() { toggleRandom("left_arm"); });
  connect(right_random_button_, &QPushButton::clicked, this,
          [this]() { toggleRandom("right_arm"); });
  connect(stop_button_, &QPushButton::clicked, this, [this]() { stopRandom(); });
  connect(reload, &QPushButton::clicked, this, [this]() {
    if (busy_ || anyRandomActive())
      return;
    model_ready_ = false;
    next_model_attempt_ = {};
    setTextIfChanged(model_status_, trUi("正在重新读取 MoveIt 目标...", "Reloading MoveIt targets..."));
    status_has_runtime_ = true;
    setTextIfChanged(status_, trUi("正在请求重新读取 MoveGroup 命名目标…", "Requesting MoveGroup named targets..."));
    updateControls();
    refresh();
  });
  connect(velocity_scale_, qOverload<double>(&QDoubleSpinBox::valueChanged), this,
          [this]() { Q_EMIT configChanged(); });
  connect(acceleration_scale_, qOverload<double>(&QDoubleSpinBox::valueChanged), this,
          [this]() { Q_EMIT configChanged(); });
  connect(lang_button_, &QToolButton::toggled, this, [this](bool checked) {
    if (english_ != checked) {
      english_ = checked;
      applyLanguage();
      Q_EMIT configChanged();
    }
  });
  applyLanguage();
}
void GoalPanel::applyLanguage() {
  if (title_label_) {
    title_label_->setText(trUi("<b>MoveIt 命名目标调试</b>", "<b>MoveIt Named Goals</b>"));
  }
  if (lang_button_) {
    lang_button_->setToolTip(trUi(
        "当前：中文（点击切换为英文）",
        "Current: English (Click for Chinese)"));
  }
  if (velocity_scale_) velocity_scale_->setSuffix(trUi(" 速度比例", " Vel Scale"));
  if (acceleration_scale_) acceleration_scale_->setSuffix(trUi(" 加速度比例", " Acc Scale"));
  if (start_tolerance_) {
    start_tolerance_->setPrefix(trUi("起点容差 ", "Start Tol "));
    start_tolerance_->setToolTip(trUi(
        "规划起点与执行前实测位置的允许差；应用到同一 MoveIt 的所有执行入口。不是终点精度、URDF限位或MIT起始入界容差。MoveIt 对移动关节使用同一数值（米）。",
        "Allowed difference between planned start and measured position before execution; applies globally to MoveIt execution."));
  }
  if (tolerance_read_) tolerance_read_->setText(trUi("读取", "Read"));
  if (tolerance_apply_) tolerance_apply_->setText(trUi("应用", "Apply"));
  if (left_box_) left_box_->setTitle(trUi("左臂 · left_arm", "Left Arm · left_arm"));
  if (right_box_) right_box_->setTitle(trUi("右臂 · right_arm", "Right Arm · right_arm"));
  if (task_controls_box_) task_controls_box_->setTitle(trUi("运动任务控制", "Motion Task Control"));
  if (stop_button_) {
    stop_button_->setToolTip(trUi(
        "取消本面板当前单次或随机执行的 MoveIt Action；不等同硬件急停。",
        "Cancels active single or random MoveIt action from this panel; NOT a hardware E-Stop."));
  }
  if (random_box_) {
    random_box_->setTitle(trUi(
        "随机测试（左右臂独立选择，执行串行调度）",
        "Random Test (Independent arm selection, serialized execution)"));
  }
  if (left_settings_button_) {
    left_settings_button_->setText(trUi("⚙ 左臂目标", "⚙ Left Goals"));
    left_settings_button_->setToolTip(trUi(
        "仅选择左臂参与随机测试的命名目标",
        "Select left-arm named targets for random testing"));
  }
  if (right_settings_button_) {
    right_settings_button_->setText(trUi("⚙ 右臂目标", "⚙ Right Goals"));
    right_settings_button_->setToolTip(trUi(
        "仅选择右臂参与随机测试的命名目标",
        "Select right-arm named targets for random testing"));
  }
  if (reload_button_) reload_button_->setText(trUi("重新读取 MoveIt 目标", "Reload MoveIt Targets"));
  if (warning_label_) {
    warning_label_->setText(trUi(
        "停止按钮请求取消 MoveIt action，不是硬件急停。机器人异常时请使用现场急停。随机测试持续执行，需现场监看。",
        "Stop requests MoveIt action cancellation and is NOT a hardware E-Stop. Use physical E-Stop in emergencies and supervise random tests."));
  }
  for (auto *button : goal_buttons_) {
    button->setToolTip(trUi(
        "从当前状态规划并执行此命名目标",
        "Plan and execute this named target from current state"));
  }
  if (model_status_) {
    if (model_ready_) {
      model_status_->setText(trUi(
          "已加载 %1 个运行时命名目标；硬件：%2",
          "Loaded %1 runtime named targets; hardware: %2")
          .arg(targets_.size())
          .arg(QString::fromStdString(hardware_summary_)));
    } else if (!model_loading_) {
      model_status_->setText(trUi("等待 MoveGroup 命名目标…", "Waiting for MoveGroup named targets..."));
    }
  }
  if (tolerance_status_) {
    if (tolerance_loaded_) {
      tolerance_status_->setText(trUi(
          "%1：%2° / %3 rad（全局执行参数%4）",
          "%1: %2° / %3 rad (global execution param%4)")
          .arg(last_tolerance_verified_
                   ? trUi("已应用并读回", "Applied & verified")
                   : trUi("当前有效值", "Active value"))
          .arg(last_tolerance_actual_ / kRadiansPerDegree, 0, 'f', 3)
          .arg(last_tolerance_actual_, 0, 'g', 8)
          .arg(last_tolerance_actual_ == 0
                   ? trUi("；当前起点校验已关闭", "; start check disabled")
                   : QString()));
    } else if (!tolerance_has_runtime_) {
      tolerance_status_->setText(trUi(
          "等待执行管理器参数服务；未修改容差。",
          "Waiting for execution manager parameter service; tolerance unchanged."));
    }
  }
  if (status_ && !status_has_runtime_) {
    status_->setText(trUi("仅规划并执行命名姿态。", "Plans and executes named poses only."));
  }
  updateControls();
}
GoalPanel::~GoalPanel() {
  spin_timer_->stop();
  next_random_timer_->stop();
  try {
    if (rclcpp::ok()) {
      if (execute_handle_ && execute_client_)
        requestExecutionStop();
      if (move_handle_ && move_client_)
        move_client_->async_cancel_goal(move_handle_);
      if (executor_ && node_)
        executor_->remove_node(node_);
    }
  } catch (const std::exception &) { /* Context may already be shutting down. */
  }
  executor_.reset();
  node_.reset();
}
void GoalPanel::onInitialize() {
  node_ = std::make_shared<rclcpp::Node>("openarmx_moveit_goal_panel");
  for(size_t arm=0;arm<2;++arm){const auto side=arm==0?"left":"right";
    guard_subs_[arm]=node_->create_subscription<openarmx_interfaces::msg::TorqueGuardStatus>(std::string("openarmx_")+side+"_hardware_params/torque_guard_status",rclcpp::QoS(1).reliable().transient_local(),
      [this,arm](openarmx_interfaces::msg::TorqueGuardStatus::ConstSharedPtr m){processGuard(arm,*m);});
  }

  params_client_ =
      node_->create_client<rcl_interfaces::srv::GetParameters>("move_group/get_parameters");
  // Humble TEM owns the live callback on its internal manager node, not
  // the outer move_group parameter store. Never write the ambiguous old
  // /move_group services when a process-wide __node remap renamed both.
  tolerance_get_client_ = node_->create_client<rcl_interfaces::srv::GetParameters>(
      "moveit_simple_controller_manager/get_parameters");
  tolerance_set_client_ = node_->create_client<rcl_interfaces::srv::SetParametersAtomically>(
      "moveit_simple_controller_manager/set_parameters_atomically");
  execution_stop_publisher_ = node_->create_publisher<std_msgs::msg::String>(
      "trajectory_execution_event", rclcpp::QoS(1).reliable());
  move_client_ =
      rclcpp_action::create_client<moveit_msgs::action::MoveGroup>(node_, "move_action");
  execute_client_ = rclcpp_action::create_client<moveit_msgs::action::ExecuteTrajectory>(
      node_, "execute_trajectory");

  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);

  status_has_runtime_ = true;
  setTextIfChanged(status_, trUi(
      "已连接面板；等待 MoveGroup 参数和 Action 服务…",
      "Panel initialized; waiting for MoveGroup parameters and action servers..."));
}
void GoalPanel::refresh() {
  if (!node_)
    return;
  if (executor_ && rclcpp::ok())
    executor_->spin_some();
  for(size_t arm=0;arm<2;++arm)
    enforceGuard(arm);

  const auto now = std::chrono::steady_clock::now();
  if (tolerance_pending_ && now >= tolerance_deadline_) {
    if (tolerance_setting_)
      tolerance_set_client_->remove_pending_request(tolerance_request_id_);
    else
      tolerance_get_client_->remove_pending_request(tolerance_request_id_);
    tolerance_pending_ = false;
    tolerance_has_runtime_ = true;
    tolerance_status_->setText(trUi(
        "容差请求超时，生效值未确认；请重新读取。",
        "Tolerance request timed out; active value unconfirmed, click Read again."));
  }
  if (!tolerance_loaded_ && !tolerance_pending_ && now >= next_tolerance_attempt_) {
    next_tolerance_attempt_ = now + std::chrono::seconds(3);
    if (tolerance_get_client_->service_is_ready())
      readStartTolerance();
    else {
      tolerance_has_runtime_ = true;
      tolerance_status_->setText(trUi(
          "未找到独立执行管理器服务；旧 launch 需更新后重启 MoveIt，或通过启动参数设置。",
          "Execution manager service not found; restart updated MoveIt launch or set via launch args."));
    }
  }
  if (stop_requested_ && execute_handle_ && now >= next_execution_stop_event_)
    requestExecutionStop();
  if (model_loading_ && now >= model_deadline_) {
    params_client_->remove_pending_request(model_request_id_);
    model_loading_ = false;
    model_status_->setText(trUi("读取 MoveGroup 模型超时，正在重试…", "MoveGroup model load timed out, retrying..."));
  }
  if (!model_ready_ && !model_loading_ && params_client_->service_is_ready() &&
      now >= next_model_attempt_) {
    model_loading_ = true;
    next_model_attempt_ = now + std::chrono::seconds(2);
    model_deadline_ = now + std::chrono::seconds(3);
    auto request = std::make_shared<rcl_interfaces::srv::GetParameters::Request>();
    request->names = {"robot_description_semantic", "robot_description"};
    using ParametersFuture =
        std::shared_future<rcl_interfaces::srv::GetParameters::Response::SharedPtr>;
    const auto pending = params_client_->async_send_request(request, [this](
                                                                         ParametersFuture future) {
      model_loading_ = false;
      try {
        const auto response = future.get();
        if (response->values.size() != 2 || response->values[0].string_value.empty() ||
            response->values[1].string_value.empty())
          throw std::runtime_error("MoveGroup模型参数不可用");
        QXmlStreamReader xml(QString::fromStdString(response->values[0].string_value));
        std::vector<Target> parsed;
        Target target;
        bool in_state = false;
        std::set<std::string> keys;
        while (!xml.atEnd()) {
          xml.readNext();
          if (xml.isStartElement() && xml.name() == QLatin1String("group_state")) {
            target = {};
            target.group = xml.attributes().value("group").toString().toStdString();
            target.name = xml.attributes().value("name").toString().toStdString();
            in_state = target.group == "left_arm" || target.group == "right_arm";
          } else if (in_state && xml.isStartElement() && xml.name() == QLatin1String("joint")) {
            bool ok = false;
            double value = xml.attributes().value("value").toDouble(&ok);
            std::string name = xml.attributes().value("name").toString().toStdString();
            if (!ok || !std::isfinite(value) || name.empty() ||
                !target.joints.emplace(name, value).second)
              throw std::runtime_error("命名目标关节值无效");
          } else if (xml.isEndElement() && xml.name() == QLatin1String("group_state")) {
            if (in_state) {
              if (target.name.empty() || target.joints.size() != 7 ||
                  !keys.insert(target.group + "/" + target.name).second)
                throw std::runtime_error("命名目标缺少七轴、名称为空或重复");
              std::string prefix =
                  target.group == "left_arm" ? "openarmx_left_joint" : "openarmx_right_joint";
              for (int i = 1; i <= 7; ++i)
                if (!target.joints.count(prefix + std::to_string(i)))
                  throw std::runtime_error("命名目标包含其他手臂或未知关节");
              parsed.push_back(target);
            }
            in_state = false;
          }
        }
        if (xml.hasError() || parsed.empty())
          throw std::runtime_error("SRDF无有效左右臂命名目标");
        QXmlStreamReader urdf(QString::fromStdString(response->values[1].string_value));
        QStringList plugins;
        while (!urdf.atEnd()) {
          urdf.readNext();
          if (urdf.isStartElement() && urdf.name() == QLatin1String("plugin"))
            plugins << urdf.readElementText();
        }
        hardware_summary_ = plugins.join(", ").toStdString();
        targets_ = std::move(parsed);
        model_ready_ = true;
        loadTargets();
        model_status_->setText(trUi(
                                   "已加载 %1 个运行时命名目标；硬件：%2",
                                   "Loaded %1 runtime named targets; hardware: %2")
                                   .arg(targets_.size())
                                   .arg(QString::fromStdString(hardware_summary_)));
        model_status_->setWordWrap(true);
        status_has_runtime_ = true;
        status_->setText(trUi(
            "就绪：点击姿态按钮即 Plan & Execute；随机测试请先选择目标。",
            "Ready: click a pose to Plan & Execute; select targets before Random Test."));
      } catch (const std::exception &error) {
        model_ready_ = false;
        model_status_->setText(trUi("加载失败：%1", "Load failed: %1").arg(QString::fromUtf8(error.what())));
      }
      updateControls();
    });
    model_request_id_ = pending.request_id;
  }
  if (now >= next_controls_refresh_) {
    next_controls_refresh_ = now + std::chrono::milliseconds(100);
    updateControls();
  }
}
void GoalPanel::loadTargets() {
  goal_buttons_.clear();
  populateTargets("left_arm");
  populateTargets("right_arm");
}
void GoalPanel::populateTargets(const std::string &group) {
  auto *holder = group == "left_arm" ? left_targets_ : right_targets_;
  if (auto *old = holder->layout()) {
    while (auto *item = old->takeAt(0)) {
      delete item->widget();
      delete item;
    }
    delete old;
  }
  auto *layout = new QVBoxLayout(holder);
  for (const auto &target : targets_)
    if (target.group == group) {
      auto *button = new QPushButton(QString::fromStdString(target.name), holder);
      button->setObjectName(QString::fromStdString(target.group + "/" + target.name));
      button->setToolTip(trUi(
          "从当前状态规划并执行此命名目标",
          "Plan and execute this named target from current state"));
      goal_buttons_.push_back(button);
      layout->addWidget(button);
      connect(button, &QPushButton::clicked, this,
              [this, target]() { requestTarget(target, false); });
    }
  layout->addStretch();
}
bool GoalPanel::guardBlocksMotion(size_t arm) const {
  return guard_seen_[arm] && guard_enabled_[arm] &&
         (guard_blocked_[arm] ||
          std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                        guard_receipt_[arm]).count() > .5);
}
void GoalPanel::enforceGuard(size_t arm, bool event_changed) {
  if (!event_changed && !guardBlocksMotion(arm))
    return;
  const std::string group = arm == 0 ? "left_arm" : "right_arm";
  const bool running = arm == 0 ? left_random_active_ : right_random_active_;
  const bool current = busy_ && current_target_.group == group;
  if (!running && !current) {
    // A controller may report ABORTED before its guard status reaches this
    // subscriber. Show the current interlock without guessing the causal order.
    if (!busy_ && current_target_.group == group) {
      status_->setText(QStringLiteral("扭矩保护/状态断流：运动入口已关闭；恢复后请重新启动。"));
      status_->setStyleSheet("padding:6px;background:#fee2e2;color:#991b1b;");
    }
    return;
  }
  stopRandom(group);
  // stopRandom cancels a random task itself; single-shot tasks use the same
  // stop latch and retain busy until the action reports its terminal result.
  if (current && !stop_requested_) {
    stop_requested_ = true;
    if (execute_handle_)
      requestExecutionStop();
    if (move_handle_)
      move_client_->async_cancel_goal(move_handle_);
  }
  status_->setText(QStringLiteral("扭矩保护/状态断流：停止当前任务；恢复后请重新启动。"));
}
void GoalPanel::processGuard(
    size_t arm, const openarmx_interfaces::msg::TorqueGuardStatus &status) {
  // QoS depth 1 may deliver only READY after a protection cycle. Event identity
  // still invalidates the previous run, as does a driver instance restart.
  const bool event_changed = (status.enabled || guard_enabled_[arm]) &&
      (guard_seen_[arm]
           ? status.instance_id != guard_instance_[arm] || status.event_id != guard_event_[arm]
           : status.event_id != 0);
  guard_instance_[arm] = status.instance_id;
  guard_event_[arm] = status.event_id;
  guard_seen_[arm] = true;
  guard_enabled_[arm] = status.enabled;
  guard_blocked_[arm] = !status.feedback_valid ||
      (status.state >= status.STOPPING && status.state != status.READY);
  guard_receipt_[arm] = std::chrono::steady_clock::now();
  if (event_changed || (status.enabled && guard_blocked_[arm]))
    ++guard_generation_[arm];
  // The executor runs on the Qt thread. Consume every delivered stop here,
  // before another callback (READY, plan result, execution result) overwrites it.
  enforceGuard(arm, event_changed);
  updateControls();
}
void GoalPanel::updateControls() {
  auto guarded=[this](size_t arm){return guardBlocksMotion(arm);};
  const bool ready = !tolerance_pending_ && model_ready_ && move_client_ && execute_client_ &&
                     move_client_->action_server_is_ready() &&
                     execute_client_->action_server_is_ready();
  const QString active_goal_key =
      busy_ ? QString::fromStdString(current_target_.group + "/" + current_target_.name)
            : QString();
  for (auto *button : goal_buttons_) {
    button->setEnabled(ready && !busy_ && !anyRandomActive() && !tolerance_pending_ &&
                       !guarded(button->objectName().startsWith("left_arm/") ? 0 : 1));
    const bool is_active = busy_ && button->objectName() == active_goal_key;
    setStyleSheetIfChanged(button, is_active ? QString::fromUtf8(kActiveGoalQss) : QString());
  }
  setButtonTextIfChanged(
      left_random_button_,
      left_random_active_ ? trUi("左臂：停止随机", "Left: Stop Random")
                          : trUi("左臂：启动随机", "Left: Start Random"));
  setButtonTextIfChanged(
      right_random_button_,
      right_random_active_ ? trUi("右臂：停止随机", "Right: Stop Random")
                           : trUi("右臂：启动随机", "Right: Start Random"));
  setStyleSheetIfChanged(
      left_random_button_,
      left_random_active_ ? QString::fromUtf8(kActiveRandomQss) : QString());
  setStyleSheetIfChanged(
      right_random_button_,
      right_random_active_ ? QString::fromUtf8(kActiveRandomQss) : QString());
  left_random_button_->setEnabled(ready && (!guarded(0)||left_random_active_) && (!stop_requested_ || !current_random_ ||
                                             current_target_.group != "left_arm"));
  right_random_button_->setEnabled(ready && (!guarded(1)||right_random_active_) && (!stop_requested_ || !current_random_ ||
                                              current_target_.group != "right_arm"));
  const bool stopping_in_flight = busy_ && (stop_requested_ || stop_all_requested_);
  setButtonTextIfChanged(
      stop_button_,
      stopping_in_flight ? trUi("正在停止...", "Stopping...")
                         : trUi("停止当前运动 / 取消 MoveIt 目标", "Stop Motion / Cancel MoveIt Goal"));
  stop_button_->setEnabled((busy_ || anyRandomActive()) && !stop_all_requested_ && !stopping_in_flight);
  velocity_scale_->setEnabled(!busy_ && !anyRandomActive());
  acceleration_scale_->setEnabled(!busy_ && !anyRandomActive());
  left_settings_button_->setEnabled(model_ready_ && !busy_ && !left_random_active_);
  right_settings_button_->setEnabled(model_ready_ && !busy_ && !right_random_active_);
  reload_button_->setEnabled(!busy_ && !anyRandomActive() && !model_loading_);
  const bool tolerance_idle = !busy_ && !anyRandomActive() && !tolerance_pending_;
  start_tolerance_->setEnabled(tolerance_idle);
  tolerance_read_->setEnabled(tolerance_idle && tolerance_get_client_ && tolerance_get_client_->service_is_ready());
  tolerance_apply_->setEnabled(tolerance_idle && tolerance_loaded_ && tolerance_set_client_ && tolerance_set_client_->service_is_ready());
}
void GoalPanel::readStartTolerance(bool verify) {
  if (!tolerance_get_client_ || tolerance_pending_ || busy_ || anyRandomActive())
    return;
  if (!tolerance_get_client_->service_is_ready()) {
    tolerance_status_->setText(QStringLiteral("执行管理器服务不可用，未读取容差。"));
    return;
  }
  auto request = std::make_shared<rcl_interfaces::srv::GetParameters::Request>();
  request->names = {kStartTolerance};
  tolerance_pending_ = true;
  tolerance_setting_ = false;
  tolerance_deadline_ = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  tolerance_status_->setText(QStringLiteral("正在读取执行管理器实际容差…"));
  const auto pending = tolerance_get_client_->async_send_request(request, [this, verify](rclcpp::Client<rcl_interfaces::srv::GetParameters>::SharedFuture future) {
    tolerance_pending_ = false;
    try {
      const auto response = future.get();
      if (response->values.size() != 1 || response->values.front().type !=
          rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE)
        throw std::runtime_error("容差参数不存在或类型不正确");
      const double actual = response->values.front().double_value;
      if (!std::isfinite(actual) || actual < 0)
        throw std::runtime_error("读取到无效容差");
      tolerance_loaded_ = true;
      tolerance_has_runtime_ = true;
      last_tolerance_actual_ = actual;
      last_tolerance_verified_ = verify;
      const QSignalBlocker blocked(start_tolerance_);
      start_tolerance_->setValue(actual / kRadiansPerDegree);
      if (verify && std::abs(actual - requested_tolerance_) > 1e-9)
        tolerance_status_->setText(trUi(
            "容差读回不一致：实际 %1 rad，请重新读取。",
            "Tolerance readback mismatch: actual %1 rad; click Read again.").arg(actual, 0, 'g', 8));
      else
        tolerance_status_->setText(trUi(
            "%1：%2° / %3 rad（全局执行参数%4）",
            "%1: %2° / %3 rad (global execution param%4)")
            .arg(verify ? trUi("已应用并读回", "Applied & verified")
                        : trUi("当前有效值", "Active value"))
            .arg(actual / kRadiansPerDegree, 0, 'f', 3).arg(actual, 0, 'g', 8)
            .arg(actual == 0 ? trUi("；当前起点校验已关闭", "; start check disabled") : QString()));
    } catch (const std::exception &e) {
      tolerance_loaded_ = false;
      tolerance_has_runtime_ = true;
      tolerance_status_->setText(trUi("容差未确认：%1", "Tolerance unconfirmed: %1").arg(QString::fromUtf8(e.what())));
    }
    updateControls();
  });
  tolerance_request_id_ = pending.request_id;
  updateControls();
}
void GoalPanel::applyStartTolerance() {
  if (!tolerance_set_client_ || tolerance_pending_ || busy_ || anyRandomActive() ||
      !tolerance_loaded_ || !tolerance_set_client_->service_is_ready())
    return;
  requested_tolerance_ = start_tolerance_->value() * kRadiansPerDegree;
  auto request = std::make_shared<rcl_interfaces::srv::SetParametersAtomically::Request>();
  request->parameters.push_back(rclcpp::Parameter(kStartTolerance, requested_tolerance_).to_parameter_msg());
  tolerance_pending_ = true;
  tolerance_setting_ = true;
  tolerance_deadline_ = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  tolerance_status_->setText(QStringLiteral("正在应用容差，等待读回确认…"));
  const auto pending = tolerance_set_client_->async_send_request(request, [this](rclcpp::Client<rcl_interfaces::srv::SetParametersAtomically>::SharedFuture future) {
    tolerance_pending_ = false;
    try {
      const auto response = future.get();
      if (!response->result.successful)
        throw std::runtime_error(response->result.reason);
      readStartTolerance(true);
    } catch (const std::exception &e) {
      tolerance_status_->setText(QStringLiteral("容差应用失败：%1").arg(QString::fromUtf8(e.what())));
    }
    updateControls();
  });
  tolerance_request_id_ = pending.request_id;
  updateControls();
}
void GoalPanel::finishStopped(const QString &message) {
  busy_ = false;
  current_random_ = false;
  stop_requested_ = false;
  execute_cancel_requested_ = false;
  stop_all_requested_ = false;
  status_->setText(message);
  updateControls();
  if (anyRandomActive())
    next_random_timer_->start();
}
QString GoalPanel::groupLabel(const std::string &group) const {
  return group == "left_arm" ? trUi("左臂", "Left Arm") : trUi("右臂", "Right Arm");
}
void GoalPanel::openRandomSettings(const std::string &group) {
  std::vector<Target> available;
  for (const auto &target : targets_)
    if (target.group == group)
      available.push_back(target);
  if (available.empty()) {
    QMessageBox::information(this, trUi("随机目标", "Random Targets"),
                             trUi("该手臂尚未从MoveGroup加载命名目标。",
                                  "No named targets loaded from MoveGroup for this arm yet."));
    return;
  }
  QDialog dialog(this);
  dialog.setWindowTitle(trUi("%1随机测试目标", "%1 Random Test Targets").arg(groupLabel(group)));
  dialog.resize(520, 600);
  auto *root = new QVBoxLayout(&dialog);
  auto *quick = new QHBoxLayout();
  auto *all = new QPushButton(trUi("全选", "Select All"), &dialog);
  auto *none = new QPushButton(trUi("全取消", "Clear All"), &dialog);
  quick->addWidget(all);
  quick->addWidget(none);
  root->addLayout(quick);
  QScrollArea area(&dialog);
  area.setWidgetResizable(true);
  auto *content = new QWidget(&area);
  auto *layout = new QVBoxLayout(content);
  std::map<std::string, QCheckBox *> boxes;
  for (const auto &target : available) {
    auto key = target.group + "/" + target.name;
    auto *cb = new QCheckBox(QString::fromStdString(target.name), content);
    cb->setChecked(checked_[key]);
    layout->addWidget(cb);
    boxes[key] = cb;
  }
  area.setWidget(content);
  root->addWidget(&area, 1);
  connect(all, &QPushButton::clicked, &dialog, [&]() {
    for (auto &entry : boxes)
      entry.second->setChecked(true);
  });
  connect(none, &QPushButton::clicked, &dialog, [&]() {
    for (auto &entry : boxes)
      entry.second->setChecked(false);
  });
  auto *buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
  buttons->button(QDialogButtonBox::Ok)->setText(trUi("保存选择", "Save Selection"));
  buttons->button(QDialogButtonBox::Cancel)->setText(trUi("取消", "Cancel"));
  root->addWidget(buttons);
  connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
  if (dialog.exec() == QDialog::Accepted) {
    for (auto &entry : boxes)
      checked_[entry.first] = entry.second->isChecked();
    Q_EMIT configChanged();
  }
}
void GoalPanel::toggleRandom(const std::string &group) {
  const bool active = group == "left_arm" ? left_random_active_ : right_random_active_;
  if (active) {
    stopRandom(group);
    return;
  }
  const size_t arm=group=="left_arm"?0:1;
  if(guardBlocksMotion(arm))return;
  if (!model_ready_ || tolerance_pending_)
    return;
  auto choices = randomTargets(group);
  if (choices.empty()) {
    QMessageBox::warning(this, trUi("未选择目标", "No Targets Selected"),
                         trUi("请打开对应手臂的齿轮，至少选择一个Goal State。",
                              "Click the arm gear button and select at least one Goal State."));
    return;
  }
  const auto guard_generation = guard_generation_[arm];
  auto answer = QMessageBox::warning(
      this, trUi("启动随机运动测试", "Start Random Motion Test"),
      trUi(
          "将以当前速度/加速度比例（%1 / %2）持续随机执行%3的 %4 个目标。停止会请求取消MoveIt "
          "action，不是硬件急停。请确认机器人周围安全并保持现场监看。是否启动？",
          "Continuously run %4 random targets on %3 at vel/acc scale (%1 / %2). Stop cancels MoveIt "
          "action and is NOT a hardware E-Stop. Confirm workspace safety and supervise. Start?")
          .arg(velocity_scale_->value())
          .arg(acceleration_scale_->value())
          .arg(groupLabel(group))
          .arg(choices.size()),
      QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
  if (answer != QMessageBox::Yes)
    return;
  if (guardBlocksMotion(arm) || guard_generation != guard_generation_[arm]) {
    status_has_runtime_ = true;
    status_->setText(trUi("确认期间触发保护；请在解除后重新启动。",
                          "Protection triggered during confirmation; restart after clearing."));
    return;
  }
  if (group == "left_arm")
    left_random_active_ = true;
  else
    right_random_active_ = true;
  stop_all_requested_ = false;
  random_count_[group] = 0;
  updateControls();
  scheduleRandomSelection();
}
void GoalPanel::stopRandom() {
  left_random_active_ = false;
  right_random_active_ = false;
  stop_all_requested_ = true;
  stop_requested_ = busy_;
  next_random_timer_->stop();
  status_->setText(busy_ ? QStringLiteral("正在停止所有任务；等待当前Action结束，期间不发送新目标。")
                         : QStringLiteral("左右臂随机测试均已停止。"));
  updateControls();
  if (execute_handle_)
    requestExecutionStop();
  if (move_handle_)
    move_client_->async_cancel_goal(move_handle_);
}
void GoalPanel::stopRandom(const std::string &group) {
  if (group == "left_arm")
    left_random_active_ = false;
  else if (group == "right_arm")
    right_random_active_ = false;
  if (current_random_ && current_target_.group == group && busy_) {
    stop_requested_ = true;
    next_random_timer_->stop();
    status_->setText(QStringLiteral("正在停止%1随机测试；等待当前Action结束。")
                         .arg(groupLabel(group)));
    if (execute_handle_)
      requestExecutionStop();
    if (move_handle_)
      move_client_->async_cancel_goal(move_handle_);
  } else if (!anyRandomActive() && !busy_) {
    next_random_timer_->stop();
    status_->setText(QStringLiteral("%1随机测试已停止。").arg(groupLabel(group)));
  } else if (anyRandomActive() && !busy_) {
    next_random_timer_->stop();
    scheduleRandomSelection();
  }
  updateControls();
}
void GoalPanel::requestExecutionStop() {
  // Same execution event as MoveGroupInterface::stop(). Some Humble
  // ExecuteTrajectory servers accept cancellation without stopping TEM.
  if (execution_stop_publisher_) {
    std_msgs::msg::String event;
    event.data = "stop";
    execution_stop_publisher_->publish(event);
  }
  next_execution_stop_event_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  if (execute_handle_ && execute_client_ && !execute_cancel_requested_) {
    execute_client_->async_cancel_goal(execute_handle_);
    execute_cancel_requested_ = true;
  }
}
std::vector<GoalPanel::Target> GoalPanel::randomTargets(const std::string &group) const {
  std::vector<Target> out;
  for (const auto &target : targets_) {
    if (target.group != group)
      continue;
    auto it = checked_.find(target.group + "/" + target.name);
    if (it != checked_.end() && it->second)
      out.push_back(target);
  }
  return out;
}
bool GoalPanel::anyRandomActive() const {
  return left_random_active_ || right_random_active_;
}
void GoalPanel::scheduleRandomSelection() {
  if (!anyRandomActive() || busy_ || stop_all_requested_)
    return;
  std::vector<std::string> active;
  if (left_random_active_ && !randomTargets("left_arm").empty())
    active.push_back("left_arm");
  if (right_random_active_ && !randomTargets("right_arm").empty())
    active.push_back("right_arm");
  if (active.empty()) {
    left_random_active_ = false;
    right_random_active_ = false;
    status_->setText(QStringLiteral("随机测试停止：活动手臂没有已选目标。"));
    updateControls();
    return;
  }
  std::string group = active.front();
  if (active.size() == 2)
    group = last_scheduled_group_ == "left_arm" ? "right_arm" : "left_arm";
  last_scheduled_group_ = group;
  auto choices = randomTargets(group);
  if (choices.empty()) {
    if (group == "left_arm")
      left_random_active_ = false;
    else
      right_random_active_ = false;
    scheduleRandomSelection();
    return;
  }
  if (choices.size() > 1)
    choices.erase(std::remove_if(choices.begin(), choices.end(),
                                 [this](const Target &t) {
                                   auto it = last_random_key_.find(t.group);
                                   return it != last_random_key_.end() &&
                                          t.group + "/" + t.name == it->second;
                                 }),
                  choices.end());
  std::uniform_int_distribution<size_t> dist(0, choices.size() - 1);
  auto target = choices[dist(rng_)];
  last_random_key_[group] = target.group + "/" + target.name;
  ++random_count_[group];
  requestTarget(target, true);
}
void GoalPanel::requestTarget(const Target &target, bool random) {
  const size_t arm=target.group=="left_arm"?0:1;
  if(guardBlocksMotion(arm)){
    enforceGuard(arm);
    status_->setText(QStringLiteral("扭矩保护尚未解除或状态断流；拒绝新目标。"));return;
  }

  if (busy_ || tolerance_pending_ || !model_ready_ || (!random && anyRandomActive()))
    return;
  if (!move_client_->action_server_is_ready() || !execute_client_->action_server_is_ready()) {
    finishCurrent(false, QStringLiteral("MoveIt Action服务不可用，未发送目标。"));
    return;
  }
  current_random_ = random;
  // A global stop between random cycles has no active action to report a
  // terminal result. Accepting an explicit new task starts a new stop context.
  stop_all_requested_ = false;
  stop_requested_ = false;
  execute_cancel_requested_ = false;
  current_target_ = target;
  busy_ = true;
  status_->setStyleSheet("padding:6px;background:#f3f4f6;");
  status_->setText(QStringLiteral("规划 %1 · %2…")
                       .arg(groupLabel(target.group), QString::fromStdString(target.name)));
  updateControls();
  sendPlan();
}
void GoalPanel::sendPlan() {
  moveit_msgs::action::MoveGroup::Goal goal;
  goal.request.group_name = current_target_.group;
  goal.request.num_planning_attempts = 3;
  goal.request.allowed_planning_time = 5.;
  goal.request.max_velocity_scaling_factor = velocity_scale_->value();
  goal.request.max_acceleration_scaling_factor = acceleration_scale_->value();
  goal.request.start_state.is_diff = true;
  goal.planning_options.plan_only = true;
  moveit_msgs::msg::Constraints constraints;
  for (const auto &joint : current_target_.joints) {
    moveit_msgs::msg::JointConstraint jc;
    jc.joint_name = joint.first;
    jc.position = joint.second;
    jc.tolerance_above = jc.tolerance_below = .001;
    jc.weight = 1.;
    constraints.joint_constraints.push_back(jc);
  }
  goal.request.goal_constraints.push_back(constraints);
  MoveClient::SendGoalOptions options;
  options.goal_response_callback = [this](auto handle) {
    enforceGuard(current_target_.group == "left_arm" ? 0 : 1);
    move_handle_ = handle;
    if (!handle)
      finishCurrent(false, QStringLiteral("MoveGroup拒绝规划请求"));
    else if (stop_requested_)
      move_client_->async_cancel_goal(handle);
  };
  options.result_callback = [this](const MoveClient::WrappedResult &result) {
    move_handle_.reset();
    enforceGuard(current_target_.group == "left_arm" ? 0 : 1);
    if (stop_requested_) {
      finishStopped(QStringLiteral("规划已结束；停止生效，未发送执行目标。"));
      return;
    }
    if (result.code != rclcpp_action::ResultCode::SUCCEEDED || !result.result ||
        result.result->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
      finishCurrent(false, QStringLiteral("规划失败：MoveIt error=%1")
                               .arg(result.result ? result.result->error_code.val : -1));
      return;
    }
    sendExecute(result.result->planned_trajectory);
  };
  move_client_->async_send_goal(goal, options);
}
void GoalPanel::sendExecute(const moveit_msgs::msg::RobotTrajectory &trajectory) {
  enforceGuard(current_target_.group == "left_arm" ? 0 : 1);
  if (stop_requested_) {
    finishStopped(QStringLiteral("已停止，未发送执行目标。"));
    return;
  }
  if (trajectory.joint_trajectory.points.empty()) {
    finishCurrent(false, QStringLiteral("规划结果为空，未执行。"));
    return;
  }
  status_->setText(
      QStringLiteral("执行 %1 · %2…")
          .arg(groupLabel(current_target_.group), QString::fromStdString(current_target_.name)));
  moveit_msgs::action::ExecuteTrajectory::Goal goal;
  goal.trajectory = trajectory;
  ExecuteClient::SendGoalOptions options;
  options.goal_response_callback = [this](auto handle) {
    enforceGuard(current_target_.group == "left_arm" ? 0 : 1);
    execute_handle_ = handle;
    if (!handle)
      finishCurrent(false, QStringLiteral("执行控制器拒绝目标"));
    else if (stop_requested_)
      requestExecutionStop();
  };
  options.result_callback = [this](const ExecuteClient::WrappedResult &result) {
    execute_handle_.reset();
    enforceGuard(current_target_.group == "left_arm" ? 0 : 1);
    if (stop_requested_) {
      const int error = result.result ? result.result->error_code.val : 0;
      if (result.code == rclcpp_action::ResultCode::CANCELED ||
          error == moveit_msgs::msg::MoveItErrorCodes::PREEMPTED)
        finishStopped(QStringLiteral("MoveIt 已确认执行中止；测试已停止。"));
      else if (result.code == rclcpp_action::ResultCode::SUCCEEDED &&
               error == moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
        finishStopped(QStringLiteral("目标已在停止请求生效前完成；未发送后续目标。"));
      else
        finishStopped(QStringLiteral("执行已结束（MoveIt error=%1）；未发送后续目标。").arg(error));
      return;
    }
    if (result.code != rclcpp_action::ResultCode::SUCCEEDED || !result.result ||
        result.result->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
      finishCurrent(false, executionErrorText(result.result ? result.result->error_code.val : -1));
      return;
    }
    finishCurrent(
        true,
        trUi("完成：%1 · %2%3", "Done: %1 · %2%3")
            .arg(groupLabel(current_target_.group), QString::fromStdString(current_target_.name),
            current_random_ ? trUi("；%1随机轮次 %2", "; %1 random cycle %2")
                                  .arg(groupLabel(current_target_.group))
                                  .arg(random_count_[current_target_.group])
                            : QString()));
  };
  execute_client_->async_send_goal(goal, options);
}
void GoalPanel::finishCurrent(bool success, const QString &message) {
  busy_ = false;
  status_->setText(message);
  status_->setStyleSheet(success ? "padding:6px;background:#dcfce7;"
                                 : "padding:6px;background:#fee2e2;color:#991b1b;");
  if (!success) {
    if (current_random_) {
      if (current_target_.group == "left_arm")
        left_random_active_ = false;
      else
        right_random_active_ = false;
    }
    next_random_timer_->stop();
  }
  if (anyRandomActive() && !stop_requested_ && !stop_all_requested_)
    next_random_timer_->start();
  current_random_ = false;
  updateControls();
}
void GoalPanel::load(const rviz_common::Config &config) {
  rviz_common::Panel::load(config);
  float value;
  if (config.mapGetFloat("VelocityScale", &value) && std::isfinite(value))
    velocity_scale_->setValue(value);
  if (config.mapGetFloat("AccelerationScale", &value) && std::isfinite(value))
    acceleration_scale_->setValue(value);
  checked_.clear();
  auto load_list = [this](const rviz_common::Config &parent, const char *name,
                          const std::string &required_group) {
    const auto selected = parent.mapGetChild(name);
    for (int i = 0; i < selected.listLength(); ++i) {
      const auto value = selected.listChildAt(i).getValue();
      if (!value.canConvert<QString>())
        continue;
      const auto key = value.toString().toStdString();
      const auto slash = key.find('/');
      if (slash == std::string::npos)
        continue;
      const auto group = key.substr(0, slash);
      if ((required_group.empty() || group == required_group) &&
          (group == "left_arm" || group == "right_arm"))
        checked_[key] = true;
    }
  };
  load_list(config, "LeftRandomTargets", "left_arm");
  load_list(config, "RightRandomTargets", "right_arm");
  // Migrate the old combined list by splitting it on the group prefix.
  load_list(config, "RandomTargets", "");
  QString lang;
  if (config.mapGetString("language", &lang)) {
    english_ = (lang.compare("en", Qt::CaseInsensitive) == 0);
    if (lang_button_) {
      QSignalBlocker blocker(lang_button_);
      lang_button_->setChecked(english_);
    }
    applyLanguage();
  }
}
void GoalPanel::save(rviz_common::Config config) const {
  rviz_common::Panel::save(config);
  config.mapSetValue("language", english_ ? "en" : "zh");
  config.mapSetValue("VelocityScale", velocity_scale_->value());
  config.mapSetValue("AccelerationScale", acceleration_scale_->value());
  auto left = config.mapMakeChild("LeftRandomTargets");
  auto right = config.mapMakeChild("RightRandomTargets");
  left.setType(rviz_common::Config::List);
  right.setType(rviz_common::Config::List);
  for (const auto &entry : checked_)
    if (entry.second) {
      const auto slash = entry.first.find('/');
      if (slash == std::string::npos)
        continue;
      const auto group = entry.first.substr(0, slash);
      if (group == "left_arm")
        left.listAppendNew().setValue(QString::fromStdString(entry.first));
      else if (group == "right_arm")
        right.listAppendNew().setValue(QString::fromStdString(entry.first));
    }
}
} // namespace openarmx_moveit_goal_panel
PLUGINLIB_EXPORT_CLASS(openarmx_moveit_goal_panel::GoalPanel, rviz_common::Panel)
