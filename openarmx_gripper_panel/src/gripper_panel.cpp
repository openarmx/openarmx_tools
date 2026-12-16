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

#include "openarmx_gripper_panel/gripper_panel.hpp"

#include <QFrame>
#include <QMetaObject>
#include <QMessageBox>
#include <QPointer>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QStringList>
#include <QTimer>
#include <pluginlib/class_list_macros.hpp>
#include <chrono>

namespace openarmx_gripper_panel
{

namespace
{
constexpr const char * kPanelButtonQss =
  "QPushButton { padding: 4px 3px; font-size: 12px; border: 1px solid #cbd5e1; border-radius: 4px; "
  "background-color: #f8fafc; color: #1e293b; }"
  "QPushButton:hover { background-color: #e2e8f0; border-color: #94a3b8; }"
  "QPushButton:pressed { background-color: #cbd5e1; border-color: #64748b; }"
  "QPushButton:disabled { background-color: #e5e7eb; color: #9ca3af; border-color: #d1d5db; }";

constexpr const char * kLangButtonQss =
  "QToolButton { padding: 2px 7px; border: 1px solid #cbd5e1; border-radius: 4px; "
  "background-color: #f8fafc; color: #334155; font-size: 11px; font-weight: 600; }"
  "QToolButton:hover { background-color: #e2e8f0; border-color: #94a3b8; }"
  "QToolButton:checked { background-color: #dbeafe; color: #1d4ed8; border-color: #93c5fd; }"
  "QToolButton:checked:hover { background-color: #bfdbfe; border-color: #60a5fa; }";

constexpr const char * kActivePresetQss =
  "QPushButton { background-color: #dbeafe; color: #1d4ed8; border: 2px solid #2563eb; "
  "border-radius: 4px; font-weight: bold; font-size: 12px; padding: 4px 3px; }"
  "QPushButton:hover { background-color: #bfdbfe; border-color: #1d4ed8; }"
  "QPushButton:pressed { background-color: #93c5fd; border-color: #1e40af; }"
  "QPushButton:disabled { background-color: #e5e7eb; color: #9ca3af; border: 1px solid #d1d5db; }";

constexpr const char * kApplyButtonQss =
  "QPushButton { background-color: #2e7d32; color: white; font-weight: bold; "
  "font-size: 14px; border-radius: 5px; border: 1px solid #1b5e20; padding: 6px 10px; }"
  "QPushButton:hover { background-color: #256628; }"
  "QPushButton:pressed { background-color: #1b4d1e; }"
  "QPushButton:disabled { background-color: #d1d5db; color: #6b7280; border-color: #cbd5e1; }";

void setStyleSheetIfChanged(QWidget * widget, const QString & css)
{
  if (widget && widget->styleSheet() != css) {
    widget->setStyleSheet(css);
  }
}
}  // namespace

GripperPanel::GripperPanel(QWidget* parent)
  : rviz_common::Panel(parent)
{
  createLayout();
}

GripperPanel::~GripperPanel()
{
  if (ros_timer_) {
    ros_timer_->stop();
  }
  if (status_timer_) {
    status_timer_->stop();
  }
  if (executor_ && node_ && rclcpp::ok()) {
    executor_->remove_node(node_);
  }
  executor_.reset();
  left_gripper_client_.reset();
  right_gripper_client_.reset();
  left_topic_pub_.reset();
  right_topic_pub_.reset();
  left_fwd_topic_pub_.reset();
  right_fwd_topic_pub_.reset();
  for (auto& channel : hand_channels_) channel.reset();
  node_.reset();
}

void GripperPanel::onInitialize()
{
  node_ = std::make_shared<rclcpp::Node>("gripper_panel_node");

  // The Action backend publishes through the legacy relay. Reserve the same
  // local channel for the lifetime of its goal, without adding a fake subscriber.
  for (int i = 0; i < 2; ++i) {
    hand_channels_[i] = std::make_unique<openarmx_jog_interlock::Channel>(
      *node_, i == 0 ? "left" : "right", rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr{});
  }
  left_gripper_client_ = rclcpp_action::create_client<control_msgs::action::GripperCommand>(
    node_, "left_gripper_controller/gripper_cmd");

  right_gripper_client_ = rclcpp_action::create_client<control_msgs::action::GripperCommand>(
    node_, "right_gripper_controller/gripper_cmd");

  left_topic_pub_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>(
    "left_gripper_controller/commands", rclcpp::QoS(1));

  right_topic_pub_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>(
    "right_gripper_controller/commands", rclcpp::QoS(1));

  left_fwd_topic_pub_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>(
    "left_gripper_forward_position_controller/commands", rclcpp::QoS(1));

  right_fwd_topic_pub_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>(
    "right_gripper_forward_position_controller/commands", rclcpp::QoS(1));

  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);

  ros_timer_ = new QTimer(this);
  connect(ros_timer_, &QTimer::timeout, this, [this]() {
    if (executor_ && rclcpp::ok()) {
      executor_->spin_some();
    }
  });
  ros_timer_->start(50);  // 20 Hz persistent executor

  status_timer_ = new QTimer(this);
  connect(status_timer_, &QTimer::timeout, this, &GripperPanel::updateConnectionStatus);
  status_timer_->start(500);
  QTimer::singleShot(250, this, &GripperPanel::updateConnectionStatus);
}

void GripperPanel::setStatusBanner(const QString& text, const QString& css)
{
  if (!status_label_) {
    return;
  }
  if (status_label_->text() != text) {
    status_label_->setText(text);
  }
  setStyleSheetIfChanged(status_label_, css);
}

GripperPanel::BackendMode GripperPanel::detectSideMode(bool is_left) const
{
  const auto & action_client = is_left ? left_gripper_client_ : right_gripper_client_;
  const auto & topic_pub = is_left ? left_topic_pub_ : right_topic_pub_;
  const auto & fwd_pub = is_left ? left_fwd_topic_pub_ : right_fwd_topic_pub_;
  if (action_client && action_client->action_server_is_ready()) {
    return BackendMode::Action;
  }
  if ((topic_pub && topic_pub->get_subscription_count() > 0) ||
      (fwd_pub && fwd_pub->get_subscription_count() > 0)) {
    return BackendMode::Topic;
  }
  return BackendMode::None;
}

void GripperPanel::updateConnectionStatus()
{
  if (!left_gripper_client_ || !right_gripper_client_) {
    return;
  }
  const BackendMode left_mode = detectSideMode(true);
  const BackendMode right_mode = detectSideMode(false);
  const int code = static_cast<int>(left_mode) * 4 + static_cast<int>(right_mode);
  if (code == last_connection_code_) {
    return;
  }
  last_connection_code_ = code;

  if (command_in_flight_) {
    return;
  }

  auto mode_tag = [this](BackendMode mode) -> QString {
    return mode == BackendMode::Action ? "Action" : (mode == BackendMode::Topic ? "Topic" : trUi("离线", "Offline"));
  };

  if (left_mode == BackendMode::None && right_mode == BackendMode::None) {
    setStatusBanner(
      trUi("⚠ 警告: 夹爪控制器未连接", "⚠ Warning: Gripper controllers not connected"),
      "padding: 6px; background-color: #ffcccc; color: #cc0000; border-radius: 3px;");
  } else if (left_mode == BackendMode::None) {
    setStatusBanner(
      trUi("⚠ 警告: 左夹爪未连接（右夹爪就绪 · %1）", "⚠ Warning: Left gripper offline (Right ready · %1)")
        .arg(mode_tag(right_mode)),
      "padding: 6px; background-color: #fff3cd; color: #856404; border-radius: 3px;");
  } else if (right_mode == BackendMode::None) {
    setStatusBanner(
      trUi("⚠ 警告: 右夹爪未连接（左夹爪就绪 · %1）", "⚠ Warning: Right gripper offline (Left ready · %1)")
        .arg(mode_tag(left_mode)),
      "padding: 6px; background-color: #fff3cd; color: #856404; border-radius: 3px;");
  } else {
    const QString proto = (left_mode == right_mode)
      ? mode_tag(left_mode)
      : QString("%1/%2").arg(mode_tag(left_mode), mode_tag(right_mode));
    setStatusBanner(
      trUi("✓ 就绪 - 所有夹爪控制器已连接 (%1)", "✓ Ready - All gripper controllers connected (%1)").arg(proto),
      "padding: 6px; background-color: #d4edda; color: #155724; border-radius: 3px;");
  }
}

void GripperPanel::updatePresetButtons(int slider_mm)
{
  setStyleSheetIfChanged(close_btn_, slider_mm == 0 ? QString::fromUtf8(kActivePresetQss) : QString());
  setStyleSheetIfChanged(half_btn_, slider_mm == 22 ? QString::fromUtf8(kActivePresetQss) : QString());
  setStyleSheetIfChanged(open_btn_, slider_mm == 44 ? QString::fromUtf8(kActivePresetQss) : QString());
}

QString GripperPanel::trUi(const char* zh, const char* en) const
{
  return english_ ? QString::fromUtf8(en) : QString::fromUtf8(zh);
}

void GripperPanel::load(const rviz_common::Config& config)
{
  rviz_common::Panel::load(config);

  // 加载保存的夹爪选择
  int gripper_index;
  if (config.mapGetInt("gripper_selection", &gripper_index))
  {
    gripper_selector_->setCurrentIndex(gripper_index);
  }
  QString lang;
  if (config.mapGetString("language", &lang))
  {
    english_ = (lang.compare("en", Qt::CaseInsensitive) == 0);
    if (lang_button_) {
      QSignalBlocker blocker(lang_button_);
      lang_button_->setChecked(english_);
    }
    applyLanguage();
  }
}

void GripperPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);

  // 保存夹爪选择
  config.mapSetValue("gripper_selection", gripper_selector_->currentIndex());
  config.mapSetValue("language", english_ ? "en" : "zh");
}

void GripperPanel::createLayout()
{
  setStyleSheet(QString::fromUtf8(kPanelButtonQss));

  QVBoxLayout* main_layout = new QVBoxLayout;
  main_layout->setSpacing(8);
  main_layout->setContentsMargins(8, 8, 8, 8);

  // 标题栏 + 中英切换按钮
  QHBoxLayout* header_layout = new QHBoxLayout;
  header_layout->setSpacing(6);
  title_label_ = new QLabel;
  title_label_->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);
  title_label_->setWordWrap(true);
  title_label_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
  header_layout->addWidget(title_label_, 1);

  lang_button_ = new QToolButton;
  lang_button_->setObjectName("lang_toggle_button");
  lang_button_->setText("CN/EN");
  lang_button_->setCheckable(true);
  lang_button_->setChecked(english_);
  lang_button_->setFixedHeight(24);
  lang_button_->setMinimumWidth(48);
  lang_button_->setCursor(Qt::PointingHandCursor);
  lang_button_->setStyleSheet(QString::fromUtf8(kLangButtonQss));
  header_layout->addWidget(lang_button_);
  main_layout->addLayout(header_layout);

  // 夹爪选择器
  selector_group_ = new QGroupBox;
  selector_group_->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
  QHBoxLayout* selector_layout = new QHBoxLayout;

  selector_label_ = new QLabel;
  gripper_selector_ = new QComboBox();
  gripper_selector_->addItem("左夹爪", "left");
  gripper_selector_->addItem("右夹爪", "right");
  gripper_selector_->addItem("双夹爪 (同步)", "both");
  gripper_selector_->setCurrentIndex(2);  // 默认选择双夹爪
  gripper_selector_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);

  selector_layout->addWidget(selector_label_);
  selector_layout->addWidget(gripper_selector_, 1);
  selector_group_->setLayout(selector_layout);
  main_layout->addWidget(selector_group_);

  // 位置控制组
  control_group_ = new QGroupBox;
  control_group_->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
  QVBoxLayout* control_layout = new QVBoxLayout;
  control_layout->setSpacing(8);

  // 滑块
  QHBoxLayout* slider_layout = new QHBoxLayout;
  slider_layout->setSpacing(6);
  slider_label_ = new QLabel;
  slider_label_->setMinimumWidth(48);
  slider_label_->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);

  position_slider_ = new QSlider(Qt::Horizontal);
  position_slider_->setRange(0, SLIDER_MAX);
  position_slider_->setValue(0);
  position_slider_->setTickPosition(QSlider::TicksBelow);
  position_slider_->setTickInterval(5);
  position_slider_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);

  value_label_ = new QLabel("0 mm");
  value_label_->setMinimumWidth(58);
  value_label_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  value_label_->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
  QFont value_font = value_label_->font();
  value_font.setPointSize(10);
  value_font.setBold(true);
  value_label_->setFont(value_font);

  slider_layout->addWidget(slider_label_);
  slider_layout->addWidget(position_slider_, 1);
  slider_layout->addWidget(value_label_);
  control_layout->addLayout(slider_layout);

  // 快捷按钮
  QHBoxLayout* quick_btn_layout = new QHBoxLayout;
  quick_btn_layout->setSpacing(6);

  close_btn_ = new QPushButton;
  half_btn_ = new QPushButton;
  open_btn_ = new QPushButton;

  close_btn_->setMinimumHeight(34);
  half_btn_->setMinimumHeight(34);
  open_btn_->setMinimumHeight(34);

  close_btn_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
  half_btn_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
  open_btn_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
  close_btn_->setMinimumWidth(72);
  half_btn_->setMinimumWidth(72);
  open_btn_->setMinimumWidth(72);

  quick_btn_layout->addWidget(close_btn_);
  quick_btn_layout->addWidget(half_btn_);
  quick_btn_layout->addWidget(open_btn_);
  control_layout->addLayout(quick_btn_layout);

  // 应用按钮
  apply_btn_ = new QPushButton;
  apply_btn_->setMinimumHeight(40);
  apply_btn_->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
  apply_btn_->setStyleSheet(QString::fromUtf8(kApplyButtonQss));
  control_layout->addWidget(apply_btn_);

  control_group_->setLayout(control_layout);
  main_layout->addWidget(control_group_);

  // 状态标签
  status_label_ = new QLabel;
  status_label_->setStyleSheet("padding: 8px; background-color: #e0e0e0; border-radius: 3px;");
  status_label_->setAlignment(Qt::AlignCenter);
  status_label_->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
  status_label_->setWordWrap(true);
  main_layout->addWidget(status_label_);

  // 使用说明
  help_label_ = new QLabel;
  help_label_->setAlignment(Qt::AlignCenter);
  help_label_->setStyleSheet("color: #666; padding: 4px;");
  help_label_->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
  help_label_->setWordWrap(true);
  main_layout->addWidget(help_label_);

  main_layout->addStretch(1);

  auto * content_widget = new QWidget;
  content_widget->setLayout(main_layout);

  auto * scroll_area = new QScrollArea;
  scroll_area->setWidget(content_widget);
  scroll_area->setWidgetResizable(true);
  scroll_area->setFrameShape(QFrame::NoFrame);
  scroll_area->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);

  auto * outer_layout = new QVBoxLayout;
  outer_layout->setContentsMargins(0, 0, 0, 0);
  outer_layout->addWidget(scroll_area);
  setLayout(outer_layout);

  updatePresetButtons(position_slider_->value());

  // 连接信号槽
  connect(position_slider_, &QSlider::valueChanged, this, &GripperPanel::onSliderChanged);
  connect(close_btn_, &QPushButton::clicked, this, &GripperPanel::onCloseClicked);
  connect(half_btn_, &QPushButton::clicked, this, &GripperPanel::onHalfClicked);
  connect(open_btn_, &QPushButton::clicked, this, &GripperPanel::onOpenClicked);
  connect(apply_btn_, &QPushButton::clicked, this, &GripperPanel::onApplyClicked);
  connect(gripper_selector_, QOverload<int>::of(&QComboBox::currentIndexChanged),
          this, &GripperPanel::onGripperSelectionChanged);
  connect(lang_button_, &QToolButton::toggled, this, [this](bool checked) {
    if (english_ != checked) {
      english_ = checked;
      applyLanguage();
      Q_EMIT configChanged();
    }
  });

  applyLanguage();
}

void GripperPanel::applyLanguage()
{
  if (title_label_) {
    title_label_->setText(trUi("<b>OpenArmX 夹爪控制</b>", "<b>OpenArmX Gripper</b>"));
  }
  if (lang_button_) {
    lang_button_->setToolTip(trUi(
      "当前：中文（点击切换为英文）",
      "Current: English (Click for Chinese)"));
  }
  if (selector_group_) {
    selector_group_->setTitle(trUi("选择夹爪", "Gripper Selection"));
  }
  if (selector_label_) {
    selector_label_->setText(trUi("控制对象:", "Target:"));
  }
  if (gripper_selector_) {
    QSignalBlocker blocker(gripper_selector_);
    gripper_selector_->setItemText(0, trUi("左夹爪", "Left Gripper"));
    gripper_selector_->setItemText(1, trUi("右夹爪", "Right Gripper"));
    gripper_selector_->setItemText(2, trUi("双夹爪 (同步)", "Both Grippers (Sync)"));
  }
  if (control_group_) {
    control_group_->setTitle(trUi("位置控制", "Position Control"));
  }
  if (slider_label_) {
    slider_label_->setText(trUi("位置:", "Pos:"));
  }
  if (close_btn_) {
    close_btn_->setText(trUi("关闭 0mm", "Close 0mm"));
  }
  if (half_btn_) {
    half_btn_->setText(trUi("半开 22mm", "Half 22mm"));
  }
  if (open_btn_) {
    open_btn_->setText(trUi("打开 44mm", "Open 44mm"));
  }
  if (apply_btn_) {
    apply_btn_->setText(command_in_flight_
      ? trUi("执行中...", "Executing...")
      : trUi("应用 - 执行命令", "Apply - Execute"));
  }
  if (help_label_) {
    help_label_->setText(trUi(
      "<small><i>提示: 选择夹爪 → 调节位置或预设 → 点击应用执行</i></small>",
      "<small><i>Tip: Select gripper → Adjust position or preset → Click Apply</i></small>"));
  }
  if (!command_in_flight_) {
    if (left_gripper_client_ && right_gripper_client_) {
      last_connection_code_ = -1;
      updateConnectionStatus();
    } else {
      setStatusBanner(
        trUi("准备就绪", "Ready"),
        "padding: 8px; background-color: #e0e0e0; border-radius: 3px;");
    }
  }
}

std::string GripperPanel::getSelectedGripper() const
{
  return gripper_selector_->currentData().toString().toStdString();
}

void GripperPanel::releaseHands()
{
  for (auto& channel : hand_channels_) channel->end();
}

void GripperPanel::sendGripperCommand(const std::string& side, double position)
{
  if (!node_ || !left_gripper_client_ || !right_gripper_client_) {
    setStatusBanner(
      trUi("✗ 发送失败: ROS 节点尚未初始化", "✗ Send failed: ROS node not initialized"),
      "padding: 8px; background-color: #ffcccc; color: #cc0000; border-radius: 3px;");
    return;
  }
  if (command_in_flight_) {
    return;
  }

  const BackendMode left_mode = detectSideMode(true);
  const BackendMode right_mode = detectSideMode(false);
  const bool left_ready = (left_mode != BackendMode::None);
  const bool right_ready = (right_mode != BackendMode::None);

  if (side == "both" && (!left_ready || !right_ready)) {
    QString offline_detail = (!left_ready && !right_ready)
      ? trUi("左右夹爪控制器均未连接", "Both gripper controllers offline")
      : (!left_ready ? trUi("左夹爪控制器未连接", "Left gripper controller offline")
                     : trUi("右夹爪控制器未连接", "Right gripper controller offline"));
    setStatusBanner(
      trUi("✗ 无法执行: %1", "✗ Cannot execute: %1").arg(offline_detail),
      "padding: 8px; background-color: #ffcccc; color: #cc0000; border-radius: 3px;");
    return;
  }
  if (side == "left" && !left_ready) {
    setStatusBanner(
      trUi("✗ 无法执行: 左夹爪控制器未连接", "✗ Cannot execute: Left gripper controller offline"),
      "padding: 8px; background-color: #ffcccc; color: #cc0000; border-radius: 3px;");
    return;
  }
  if (side == "right" && !right_ready) {
    setStatusBanner(
      trUi("✗ 无法执行: 右夹爪控制器未连接", "✗ Cannot execute: Right gripper controller offline"),
      "padding: 8px; background-color: #ffcccc; color: #cc0000; border-radius: 3px;");
    return;
  }

  const bool send_left = (side == "both" || side == "left");
  const bool send_right = (side == "both" || side == "right");
  const bool left_action = send_left && (left_mode == BackendMode::Action);
  const bool right_action = send_right && (right_mode == BackendMode::Action);

  for (int i = 0; i < 2; ++i) {
    if (!(i == 0 ? send_left : send_right)) continue;
    const auto source = hand_channels_[i]->begin();
    if (source != openarmx_jog_interlock::Source::Idle) {
      releaseHands();
      const auto hand = i == 0 ? trUi("左夹爪", "Left gripper") : trUi("右夹爪", "Right gripper");
      setStatusBanner(trUi("%1通道忙或不可用，请等待释放后重试", "%1 busy or unavailable. Retry after release.").arg(hand),
        "padding: 8px; background-color: #fff3cd; color: #856404; border-radius: 3px;");
      return;
    }
  }
  auto publish_topic = [&](bool is_left) {
    auto & pub = is_left ? left_topic_pub_ : right_topic_pub_;
    auto & fwd_pub = is_left ? left_fwd_topic_pub_ : right_fwd_topic_pub_;
    std_msgs::msg::Float64MultiArray msg;
    msg.data.push_back(position);
    if (pub && pub->get_subscription_count() > 0) {
      pub->publish(msg);
    } else if (fwd_pub && fwd_pub->get_subscription_count() > 0) {
      fwd_pub->publish(msg);
    } else if (pub) {
      pub->publish(msg);
    }
  };
  if (send_left && !left_action) {
    publish_topic(true);
  }
  if (send_right && !right_action) {
    publish_topic(false);
  }

  const QString target_label = (side == "both")
    ? trUi("双夹爪", "Both Grippers")
    : (side == "left" ? trUi("左夹爪", "Left Gripper") : trUi("右夹爪", "Right Gripper"));
  const double target_mm = position * 1000.0;
  const int action_count = (left_action ? 1 : 0) + (right_action ? 1 : 0);
  if (action_count == 0) {
    releaseHands();
    setStatusBanner(
      trUi("✓ 已下发 (Topic): %1 → %2 mm", "✓ Sent (Topic): %1 → %2 mm")
        .arg(target_label).arg(target_mm, 0, 'f', 1),
      "padding: 8px; background-color: #d4edda; color: #155724; border-radius: 3px;");
    return;
  }

  using GripperAction = control_msgs::action::GripperCommand;
  using GoalHandle = rclcpp_action::ClientGoalHandle<GripperAction>;

  auto goal_msg = GripperAction::Goal();
  goal_msg.command.position = position;
  goal_msg.command.max_effort = 10.0;

  struct BatchState
  {
    int remaining{0};
    bool ok{true};
    QStringList errors;
  };
  auto batch = std::make_shared<BatchState>();
  batch->remaining = action_count;

  const uint64_t generation = ++command_generation_;
  command_in_flight_ = true;
  apply_btn_->setEnabled(false);
  apply_btn_->setText(trUi("执行中...", "Executing..."));

  setStatusBanner(
    trUi("正在执行: %1 → %2 mm", "Executing: %1 → %2 mm").arg(target_label).arg(target_mm, 0, 'f', 1),
    "padding: 8px; background-color: #e0f2fe; color: #0369a1; border-radius: 3px;");

  QPointer<GripperPanel> guard(this);
  auto finalize_if_done = [guard, batch, generation, target_label, target_mm]() {
    if (!guard || guard->command_generation_ != generation || batch->remaining > 0) {
      return;
    }
    guard->releaseHands();
    guard->command_in_flight_ = false;
    guard->apply_btn_->setEnabled(true);
    guard->apply_btn_->setText(guard->trUi("应用 - 执行命令", "Apply - Execute"));
    if (batch->ok) {
      guard->setStatusBanner(
        guard->trUi("✓ 执行完成: %1 → %2 mm", "✓ Completed: %1 → %2 mm")
          .arg(target_label).arg(target_mm, 0, 'f', 1),
        "padding: 8px; background-color: #d4edda; color: #155724; border-radius: 3px;");
    } else {
      guard->setStatusBanner(
        guard->trUi("✗ 执行失败: %1", "✗ Execution failed: %1")
          .arg(batch->errors.join(guard->trUi("；", "; "))),
        "padding: 8px; background-color: #ffcccc; color: #cc0000; border-radius: 3px;");
    }
  };

  auto make_options = [&](const QString & arm_name) {
    rclcpp_action::Client<GripperAction>::SendGoalOptions options;
    options.goal_response_callback =
      [guard, batch, generation, arm_name, finalize_if_done](GoalHandle::SharedPtr handle) {
        if (!guard) {
          return;
        }
        QMetaObject::invokeMethod(
          guard,
          [guard, batch, generation, arm_name, handle, finalize_if_done]() {
            if (!guard || guard->command_generation_ != generation) {
              return;
            }
            if (!handle) {
              batch->ok = false;
              batch->errors << guard->trUi("%1目标被拒绝", "%1 goal rejected").arg(arm_name);
              --batch->remaining;
              finalize_if_done();
            }
          },
          Qt::QueuedConnection);
      };
    options.result_callback =
      [guard, batch, generation, arm_name, finalize_if_done](const GoalHandle::WrappedResult & result) {
        if (!guard) {
          return;
        }
        QMetaObject::invokeMethod(
          guard,
          [guard, batch, generation, arm_name, result, finalize_if_done]() {
            if (!guard || guard->command_generation_ != generation) {
              return;
            }
            if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
              batch->ok = false;
              const QString reason = (result.code == rclcpp_action::ResultCode::CANCELED)
                ? guard->trUi("动作已取消", " action canceled")
                : guard->trUi("动作执行中止", " action aborted");
              batch->errors << QString("%1%2").arg(arm_name, reason);
            }
            --batch->remaining;
            finalize_if_done();
          },
          Qt::QueuedConnection);
      };
    return options;
  };

  if (right_action) {
    right_gripper_client_->async_send_goal(goal_msg, make_options(trUi("右夹爪", "Right gripper")));
  }
  if (left_action) {
    left_gripper_client_->async_send_goal(goal_msg, make_options(trUi("左夹爪", "Left gripper")));
  }

  QTimer::singleShot(8000, this, [guard, generation]() {
    if (!guard || !guard->command_in_flight_ || guard->command_generation_ != generation) {
      return;
    }
    ++guard->command_generation_;
    guard->releaseHands();
    guard->command_in_flight_ = false;
    guard->apply_btn_->setEnabled(true);
    guard->apply_btn_->setText(guard->trUi("应用 - 执行命令", "Apply - Execute"));
    guard->setStatusBanner(
      guard->trUi("⚠ 执行超时: 夹爪控制器未在 8 秒内返回结果",
                  "⚠ Timeout: Gripper controller did not finish within 8 s"),
      "padding: 8px; background-color: #fff3cd; color: #856404; border-radius: 3px;");
  });
}

// 槽函数实现
void GripperPanel::onSliderChanged(int value)
{
  value_label_->setText(QString("%1 mm").arg(value));
  updatePresetButtons(value);
}

void GripperPanel::onGripperSelectionChanged(int index)
{
  QString gripper_name = gripper_selector_->itemText(index);
  if (!command_in_flight_) {
    setStatusBanner(
      trUi("已选择: %1", "Selected: %1").arg(gripper_name),
      "padding: 8px; background-color: #e0e0e0; border-radius: 3px;");
  }
}

void GripperPanel::onCloseClicked()
{
  position_slider_->setValue(0);
  updatePresetButtons(0);
  if (!command_in_flight_) {
    setStatusBanner(
      trUi("已预选 0 mm，点击应用执行", "Preset 0 mm selected; click Apply to execute"),
      "padding: 8px; background-color: #e0f2fe; color: #0369a1; border-radius: 3px;");
  }
}

void GripperPanel::onHalfClicked()
{
  position_slider_->setValue(22);
  updatePresetButtons(22);
  if (!command_in_flight_) {
    setStatusBanner(
      trUi("已预选 22 mm，点击应用执行", "Preset 22 mm selected; click Apply to execute"),
      "padding: 8px; background-color: #e0f2fe; color: #0369a1; border-radius: 3px;");
  }
}

void GripperPanel::onOpenClicked()
{
  position_slider_->setValue(44);
  updatePresetButtons(44);
  if (!command_in_flight_) {
    setStatusBanner(
      trUi("已预选 44 mm，点击应用执行", "Preset 44 mm selected; click Apply to execute"),
      "padding: 8px; background-color: #e0f2fe; color: #0369a1; border-radius: 3px;");
  }
}

void GripperPanel::onApplyClicked()
{
  double position = position_slider_->value() / 1000.0;
  std::string side = getSelectedGripper();
  sendGripperCommand(side, position);
}

}  // namespace openarmx_gripper_panel

PLUGINLIB_EXPORT_CLASS(openarmx_gripper_panel::GripperPanel, rviz_common::Panel)
