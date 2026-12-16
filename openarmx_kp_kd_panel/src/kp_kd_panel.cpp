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

#include "openarmx_kp_kd_panel/kp_kd_panel.hpp"

#include <QGroupBox>
#include <QMessageBox>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QPointer>
#include <QStringList>
#include <cmath>
#include <algorithm>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <chrono>
#include <sstream>
#include <iomanip>

using namespace std::chrono_literals;

namespace openarmx_kp_kd_panel {

namespace {
constexpr const char * kPanelButtonQss =
  "QPushButton { padding: 4px 8px; border: 1px solid #cbd5e1; border-radius: 4px; "
  "background-color: #f8fafc; color: #1e293b; }"
  "QPushButton:hover { background-color: #e2e8f0; border-color: #94a3b8; }"
  "QPushButton:pressed { background-color: #cbd5e1; border-color: #64748b; }"
  "QPushButton:disabled { background-color: #e5e7eb; color: #9ca3af; border-color: #d1d5db; }";

constexpr const char * kResetButtonQss =
  "QPushButton { background-color: #f57c00; color: white; font-weight: bold; "
  "border-radius: 4px; border: 1px solid #ef6c00; padding: 4px 8px; }"
  "QPushButton:hover { background-color: #ef6c00; }"
  "QPushButton:pressed { background-color: #d84315; }"
  "QPushButton:disabled { background-color: #d1d5db; color: #6b7280; border-color: #cbd5e1; }";

constexpr const char * kApplyButtonQss =
  "QPushButton { background-color: #2e7d32; color: white; font-weight: bold; "
  "padding: 10px; border-radius: 5px; border: 1px solid #1b5e20; }"
  "QPushButton:hover { background-color: #256628; }"
  "QPushButton:pressed { background-color: #1b4d1e; }"
  "QPushButton:disabled { background-color: #d1d5db; color: #6b7280; border-color: #cbd5e1; }";

constexpr const char * kLangButtonQss =
  "QToolButton { padding: 2px 7px; border: 1px solid #cbd5e1; border-radius: 4px; "
  "background-color: #f8fafc; color: #334155; font-size: 11px; font-weight: 600; }"
  "QToolButton:hover { background-color: #e2e8f0; border-color: #94a3b8; }"
  "QToolButton:checked { background-color: #dbeafe; color: #1d4ed8; border-color: #93c5fd; }"
  "QToolButton:checked:hover { background-color: #bfdbfe; border-color: #60a5fa; }";

void setStyleSheetIfChanged(QWidget * widget, const QString & css)
{
  if (widget && widget->styleSheet() != css) {
    widget->setStyleSheet(css);
  }
}
} // namespace

KpKdPanel::KpKdPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  setupUi();
}

KpKdPanel::~KpKdPanel()
{
  // Qt会自动清理子widget
}

void KpKdPanel::onInitialize()
{
  // 从RViz的DisplayContext获取ROS节点
  auto * display_context = getDisplayContext();
  if (!display_context) {
    RCLCPP_ERROR(rclcpp::get_logger("KpKdPanel"), "DisplayContext is null; skipping ROS initialization");
    return;
  }
  auto ros_node_abstraction = display_context->getRosNodeAbstraction().lock();
  if (ros_node_abstraction) {
    node_ = ros_node_abstraction->get_raw_node();

    // 根据当前选择的手臂设置控制模式
    if (arm_selector_) {
      control_mode_ = arm_selector_->currentData().toInt();
    }

    setupRos();
  } else {
    RCLCPP_ERROR(rclcpp::get_logger("KpKdPanel"), "Failed to get ROS node");
  }
}

QString KpKdPanel::trUi(const char * zh, const char * en) const
{
  return english_ ? QString::fromUtf8(en) : QString::fromUtf8(zh);
}

void KpKdPanel::setupUi()
{
  setStyleSheet(QString::fromUtf8(kPanelButtonQss));

  // 主布局
  auto * main_layout = new QVBoxLayout;
  main_layout->setContentsMargins(6, 6, 6, 6);
  main_layout->setSpacing(6);

  // 标题 + CN/EN 切换按钮
  auto * header_layout = new QHBoxLayout;
  header_layout->setSpacing(6);
  title_label_ = new QLabel;
  title_label_->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);
  title_label_->setWordWrap(true);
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

  // 手臂选择组
  arm_selection_group_ = new QGroupBox;
  auto * arm_selection_layout = new QHBoxLayout;
  arm_label_ = new QLabel;
  arm_selector_ = new QComboBox;
  arm_selector_->addItem("右臂 (Right)", 0);   // 仅右臂
  arm_selector_->addItem("左臂 (Left)", 1);    // 仅左臂
  arm_selector_->addItem("双臂 (Both)", 2);    // 双臂
  arm_selector_->setCurrentIndex(2);  // 默认选择双臂
  arm_selection_layout->addWidget(arm_label_);
  arm_selection_layout->addWidget(arm_selector_, 1);
  arm_selection_group_->setLayout(arm_selection_layout);
  main_layout->addWidget(arm_selection_group_);

  // 命名空间输入组（多机器人时使用）
  ns_group_ = new QGroupBox;
  auto * ns_layout = new QHBoxLayout;
  ns_label_ = new QLabel;
  namespace_input_ = new QLineEdit;
  ns_layout->addWidget(ns_label_);
  ns_layout->addWidget(namespace_input_, 1);
  ns_group_->setLayout(ns_layout);
  main_layout->addWidget(ns_group_);

  // 手臂关节 KP控制组
  kp_group_ = new QGroupBox;
  auto * kp_layout = new QVBoxLayout;

  // KP标签和值显示
  auto * kp_label_layout = new QHBoxLayout;
  kp_label_ = new QLabel;
  kp_value_label_ = new QLabel("100% | J1-4: 150.0, J5-7: 50.0");
  kp_value_label_->setWordWrap(true);
  kp_value_label_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
  kp_label_layout->addWidget(kp_label_);
  kp_label_layout->addWidget(kp_value_label_, 1);
  kp_layout->addLayout(kp_label_layout);

  // KP滑轨和重置按钮
  auto * kp_slider_layout = new QHBoxLayout;
  kp_slider_ = new QSlider(Qt::Horizontal);
  kp_slider_->setRange(0, ARM_KP_SLIDER_MAX);
  kp_slider_->setValue(DEFAULT_ARM_KP);
  kp_slider_->setTickPosition(QSlider::TicksBelow);
  kp_slider_->setTickInterval(25);
  kp_slider_layout->addWidget(kp_slider_, 1);

  reset_arm_kp_button_ = new QPushButton;
  reset_arm_kp_button_->setMaximumWidth(86);
  reset_arm_kp_button_->setStyleSheet(QString::fromUtf8(kResetButtonQss));
  kp_slider_layout->addWidget(reset_arm_kp_button_);

  kp_layout->addLayout(kp_slider_layout);

  // KP范围提示
  kp_hint_label_ = new QLabel;
  kp_hint_label_->setWordWrap(true);
  kp_hint_label_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
  kp_hint_label_->setStyleSheet("color: gray; font-size: 10px;");
  kp_layout->addWidget(kp_hint_label_);

  kp_group_->setLayout(kp_layout);
  main_layout->addWidget(kp_group_);

  // 手臂关节 KD控制组
  kd_group_ = new QGroupBox;
  auto * kd_layout = new QVBoxLayout;

  // KD标签和值显示
  auto * kd_label_layout = new QHBoxLayout;
  kd_label_ = new QLabel;
  kd_value_label_ = new QLabel("100% | J1/2/4: 15.00, J3: 20.00, J5-7: 2.50");
  kd_value_label_->setWordWrap(true);
  kd_value_label_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
  kd_label_layout->addWidget(kd_label_);
  kd_label_layout->addWidget(kd_value_label_, 1);
  kd_layout->addLayout(kd_label_layout);

  // KD滑轨和重置按钮
  auto * kd_slider_layout = new QHBoxLayout;
  kd_slider_ = new QSlider(Qt::Horizontal);
  kd_slider_->setRange(0, ARM_KD_SLIDER_MAX);
  kd_slider_->setValue(DEFAULT_ARM_KD);
  kd_slider_->setTickPosition(QSlider::TicksBelow);
  kd_slider_->setTickInterval(25);
  kd_slider_layout->addWidget(kd_slider_, 1);

  reset_arm_kd_button_ = new QPushButton;
  reset_arm_kd_button_->setMaximumWidth(86);
  reset_arm_kd_button_->setStyleSheet(QString::fromUtf8(kResetButtonQss));
  kd_slider_layout->addWidget(reset_arm_kd_button_);

  kd_layout->addLayout(kd_slider_layout);

  // KD范围提示
  kd_hint_label_ = new QLabel;
  kd_hint_label_->setWordWrap(true);
  kd_hint_label_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
  kd_hint_label_->setStyleSheet("color: gray; font-size: 10px;");
  kd_layout->addWidget(kd_hint_label_);

  kd_group_->setLayout(kd_layout);
  main_layout->addWidget(kd_group_);

  // ========== 夹爪控制组 ==========
  gripper_group_ = new QGroupBox;
  gripper_group_->setStyleSheet("QGroupBox { font-weight: bold; color: #2196F3; }");
  auto * gripper_main_layout = new QVBoxLayout;

  // 夹爪KP控制
  auto * gripper_kp_layout = new QHBoxLayout;
  gripper_kp_label_ = new QLabel;
  gripper_kp_value_label_ = new QLabel("100% | 50.0");
  gripper_kp_layout->addWidget(gripper_kp_label_);
  gripper_kp_layout->addWidget(gripper_kp_value_label_);
  gripper_kp_layout->addStretch();
  gripper_main_layout->addLayout(gripper_kp_layout);

  auto * gripper_kp_slider_layout = new QHBoxLayout;
  gripper_kp_slider_ = new QSlider(Qt::Horizontal);
  gripper_kp_slider_->setRange(0, GRIPPER_KP_SLIDER_MAX);
  gripper_kp_slider_->setValue(DEFAULT_GRIPPER_KP);
  gripper_kp_slider_->setTickPosition(QSlider::TicksBelow);
  gripper_kp_slider_->setTickInterval(25);
  gripper_kp_slider_layout->addWidget(gripper_kp_slider_, 1);

  reset_gripper_kp_button_ = new QPushButton;
  reset_gripper_kp_button_->setMaximumWidth(96);
  reset_gripper_kp_button_->setStyleSheet(QString::fromUtf8(kResetButtonQss));
  gripper_kp_slider_layout->addWidget(reset_gripper_kp_button_);

  gripper_main_layout->addLayout(gripper_kp_slider_layout);

  gripper_kp_hint_label_ = new QLabel;
  gripper_kp_hint_label_->setWordWrap(true);
  gripper_kp_hint_label_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
  gripper_kp_hint_label_->setStyleSheet("color: gray; font-size: 10px;");
  gripper_main_layout->addWidget(gripper_kp_hint_label_);

  // 夹爪KD控制
  auto * gripper_kd_layout = new QHBoxLayout;
  gripper_kd_label_ = new QLabel;
  gripper_kd_value_label_ = new QLabel("100% | 2.50");
  gripper_kd_layout->addWidget(gripper_kd_label_);
  gripper_kd_layout->addWidget(gripper_kd_value_label_);
  gripper_kd_layout->addStretch();
  gripper_main_layout->addLayout(gripper_kd_layout);

  auto * gripper_kd_slider_layout = new QHBoxLayout;
  gripper_kd_slider_ = new QSlider(Qt::Horizontal);
  gripper_kd_slider_->setRange(0, GRIPPER_KD_SLIDER_MAX);
  gripper_kd_slider_->setValue(DEFAULT_GRIPPER_KD);
  gripper_kd_slider_->setTickPosition(QSlider::TicksBelow);
  gripper_kd_slider_->setTickInterval(25);
  gripper_kd_slider_layout->addWidget(gripper_kd_slider_, 1);

  reset_gripper_kd_button_ = new QPushButton;
  reset_gripper_kd_button_->setMaximumWidth(86);
  reset_gripper_kd_button_->setStyleSheet(QString::fromUtf8(kResetButtonQss));
  gripper_kd_slider_layout->addWidget(reset_gripper_kd_button_);

  gripper_main_layout->addLayout(gripper_kd_slider_layout);

  gripper_kd_hint_label_ = new QLabel;
  gripper_kd_hint_label_->setWordWrap(true);
  gripper_kd_hint_label_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
  gripper_kd_hint_label_->setStyleSheet("color: gray; font-size: 10px;");
  gripper_main_layout->addWidget(gripper_kd_hint_label_);

  gripper_group_->setLayout(gripper_main_layout);
  main_layout->addWidget(gripper_group_);

  // 应用按钮
  apply_button_ = new QPushButton;
  apply_button_->setStyleSheet(QString::fromUtf8(kApplyButtonQss));
  main_layout->addWidget(apply_button_);

  // 状态标签
  status_label_ = new QLabel;
  status_label_->setWordWrap(true);
  status_label_->setStyleSheet("background-color: #f0f0f0; padding: 5px; border-radius: 3px;");
  main_layout->addWidget(status_label_);
  mode_label_ = new QLabel;
  mode_label_->setObjectName("mode_banner");
  mode_label_->setWordWrap(true);
  mode_label_->setStyleSheet("background:#fef3c7;color:#92400e;padding:5px");
  main_layout->addWidget(mode_label_);

  // 电机信息提示
  info_label_ = new QLabel;
  info_label_->setWordWrap(true);
  info_label_->setStyleSheet("color: #666; padding: 5px;");
  main_layout->addWidget(info_label_);

  main_layout->addStretch();

  // 创建容器widget来包含所有内容
  auto * container_widget = new QWidget;
  container_widget->setLayout(main_layout);

  // 创建滚动区域
  auto * scroll_area = new QScrollArea;
  scroll_area->setWidget(container_widget);
  scroll_area->setWidgetResizable(true);  // 允许widget自动调整大小
  scroll_area->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);  // 禁用水平滚动条
  scroll_area->setVerticalScrollBarPolicy(Qt::ScrollBarAsNeeded);     // 需要时显示垂直滚动条
  scroll_area->setFrameShape(QFrame::NoFrame);  // 去掉边框

  // 设置面板的主布局（单页滑轨视图）
  auto * panel_layout = new QVBoxLayout;
  panel_layout->setContentsMargins(0, 0, 0, 0);  // 去掉边距
  panel_layout->addWidget(scroll_area);
  setLayout(panel_layout);

  // 连接信号和槽 - 手臂选择
  connect(arm_selector_, QOverload<int>::of(&QComboBox::currentIndexChanged),
          this, &KpKdPanel::onArmSelectionChanged);

  // 连接信号和槽 - 命名空间输入（完成编辑后重建连接，避免逐字符重建客户端）
  connect(namespace_input_, &QLineEdit::editingFinished, this, [this]() {
    onNamespaceChanged(namespace_input_->text());
  });

  // 连接信号和槽 - 手臂关节滑轨
  connect(kp_slider_, &QSlider::valueChanged, this, &KpKdPanel::onKpSliderChanged);
  connect(kd_slider_, &QSlider::valueChanged, this, &KpKdPanel::onKdSliderChanged);

  // 连接信号和槽 - 手臂关节重置按钮
  connect(reset_arm_kp_button_, &QPushButton::clicked, this, &KpKdPanel::onResetArmKp);
  connect(reset_arm_kd_button_, &QPushButton::clicked, this, &KpKdPanel::onResetArmKd);

  // 连接信号和槽 - 夹爪滑轨
  connect(gripper_kp_slider_, &QSlider::valueChanged, this, &KpKdPanel::onGripperKpSliderChanged);
  connect(gripper_kd_slider_, &QSlider::valueChanged, this, &KpKdPanel::onGripperKdSliderChanged);

  // 连接信号和槽 - 夹爪重置按钮
  connect(reset_gripper_kp_button_, &QPushButton::clicked, this, &KpKdPanel::onResetGripperKp);
  connect(reset_gripper_kd_button_, &QPushButton::clicked, this, &KpKdPanel::onResetGripperKd);

  // 应用按钮
  connect(apply_button_, &QPushButton::clicked, this, &KpKdPanel::onApplyClicked);

  connect(lang_button_, &QToolButton::toggled, this, [this](bool checked) {
    if (english_ != checked) {
      english_ = checked;
      applyLanguage();
      Q_EMIT configChanged();
    }
  });

  // 初始化显示
  updateLabels();
  mode_monitor_ = new MitModeMonitor(this);
  applyLanguage();
  updateModeControls();
}

void KpKdPanel::applyLanguage()
{
  if (title_label_) {
    title_label_->setText(trUi("<b>机器人KP/KD控制面板</b>", "<b>Robot KP/KD Control Panel</b>"));
  }
  if (lang_button_) {
    lang_button_->setToolTip(trUi(
      "当前：中文（点击切换为英文）",
      "Current: English (Click for Chinese)"));
  }
  if (arm_selection_group_) arm_selection_group_->setTitle(trUi("手臂选择", "Arm Selection"));
  if (arm_label_) arm_label_->setText(trUi("控制手臂:", "Target Arm:"));
  if (arm_selector_) {
    QSignalBlocker blocker(arm_selector_);
    arm_selector_->setItemText(0, trUi("右臂 (Right)", "Right Arm"));
    arm_selector_->setItemText(1, trUi("左臂 (Left)", "Left Arm"));
    arm_selector_->setItemText(2, trUi("双臂 (Both)", "Both Arms"));
  }
  if (ns_group_) {
    ns_group_->setTitle(trUi(
      "机器人命名空间（单机器人留空）",
      "Robot Namespace (Optional)"));
  }
  if (ns_label_) ns_label_->setText(trUi("命名空间:", "Namespace:"));
  if (namespace_input_) {
    namespace_input_->setPlaceholderText(trUi(
      "例: robot1（单机器人留空，回车生效）",
      "e.g. robot1 (optional, press Enter)"));
  }
  if (kp_group_) kp_group_->setTitle(trUi("手臂关节 KP 刚度参数 (Joint 1-7)", "Arm Joint KP Stiffness (Joint 1-7)"));
  if (kp_label_) kp_label_->setText(trUi("KP值:", "KP:"));
  if (reset_arm_kp_button_) reset_arm_kp_button_->setText(trUi("恢复默认", "Reset"));
  if (kp_hint_label_) {
    kp_hint_label_->setText(trUi(
      "比例: 0%-250%（100% = 启动默认: J1-4=150, J5-7=50）",
      "Scale: 0%-250% (100% = default: J1-4=150, J5-7=50)"));
  }
  if (kd_group_) kd_group_->setTitle(trUi("手臂关节 KD 阻尼参数 (Joint 1-7)", "Arm Joint KD Damping (Joint 1-7)"));
  if (kd_label_) kd_label_->setText(trUi("KD值:", "KD:"));
  if (reset_arm_kd_button_) reset_arm_kd_button_->setText(trUi("恢复默认", "Reset"));
  if (kd_hint_label_) {
    kd_hint_label_->setText(trUi(
      "比例: 0%-200%（100% = 启动默认: J1/2/4=15, J3=20, J5-7=2.5）",
      "Scale: 0%-200% (100% = default: J1/2/4=15, J3=20, J5-7=2.5)"));
  }
  if (gripper_group_) gripper_group_->setTitle(trUi("夹爪 KP/KD 参数 (Joint 8)", "Gripper KP/KD (Joint 8)"));
  if (gripper_kp_label_) gripper_kp_label_->setText(trUi("夹爪 KP:", "Gripper KP:"));
  if (reset_gripper_kp_button_) reset_gripper_kp_button_->setText(trUi("恢复默认", "Reset"));
  if (gripper_kp_hint_label_) {
    gripper_kp_hint_label_->setText(trUi(
      "比例: 0%-250% → 0-125 (OB00电机) | 默认: 100% (50.0)",
      "Scale: 0%-250% → 0-125 (OB00) | Default: 100% (50.0)"));
  }
  if (gripper_kd_label_) gripper_kd_label_->setText(trUi("夹爪 KD:", "Gripper KD:"));
  if (reset_gripper_kd_button_) reset_gripper_kd_button_->setText(trUi("恢复默认", "Reset"));
  if (gripper_kd_hint_label_) {
    gripper_kd_hint_label_->setText(trUi(
      "比例: 0%-200% → 0-5.0 (OB00电机) | 默认: 100% (2.5)",
      "Scale: 0%-200% → 0-5.0 (OB00) | Default: 100% (2.5)"));
  }
  if (apply_button_) apply_button_->setText(trUi("应用KP/KD到所有关节", "Apply KP/KD to All Joints"));
  if (info_label_) {
    info_label_->setText(trUi(
      "<small><b>启动默认配置 (100%):</b><br>"
      "• Joint 1/2/4 (OB04/OB03): KP=150, KD=15<br>"
      "• Joint 3 (OB03): KP=150, KD=20<br>"
      "• Joint 5-7 (OB00): KP=50, KD=2.5<br>"
      "• Joint 8 夹爪 (OB00): KP=50, KD=2.5</small>",
      "<small><b>Startup Defaults (100%):</b><br>"
      "• Joint 1/2/4 (OB04/OB03): KP=150, KD=15<br>"
      "• Joint 3 (OB03): KP=150, KD=20<br>"
      "• Joint 5-7 (OB00): KP=50, KD=2.5<br>"
      "• Joint 8 Gripper (OB00): KP=50, KD=2.5</small>"));
  }
  if (mode_label_) {
    if (mode_monitor_ && node_) {
      mode_label_->setText(mode_monitor_->state().displayText(english_));
    } else {
      mode_label_->setText(trUi(
        "正在确认 FPC/JTC 模式；MIT 增益调参已禁用",
        "Verifying FPC/JTC mode; MIT gain tuning disabled"));
    }
  }
  if (status_label_ && !status_has_custom_message_) {
    status_label_->setText(trUi("状态: 等待连接...", "Status: Waiting for connection..."));
  }
}

void KpKdPanel::updateModeControls()
{
  const bool enabled = mode_monitor_ && mode_monitor_->allowed() && !legacy_applying_;
  const QList<QWidget *> controls = {
    kp_slider_, kd_slider_, gripper_kp_slider_, gripper_kd_slider_,
    reset_arm_kp_button_, reset_arm_kd_button_, reset_gripper_kp_button_,
    reset_gripper_kd_button_, apply_button_};
  for (auto *control : controls) control->setEnabled(enabled);
  if (mode_label_ && mode_monitor_) {
    const auto state = mode_monitor_->allowed();
    setStyleSheetIfChanged(mode_label_, state
      ? "background:#dcfce7;color:#166534;padding:5px"
      : "background:#fef3c7;color:#92400e;padding:5px");
  }
}

void KpKdPanel::setupRos()
{
  if (!node_) {
    RCLCPP_ERROR(rclcpp::get_logger("KpKdPanel"), "Node is null, cannot setup ROS");
    status_has_custom_message_ = true;
    status_label_->setText(trUi("错误: ROS节点未初始化", "Error: ROS node not initialized"));
    setStyleSheetIfChanged(status_label_, "background-color: #ffcccc; padding: 5px; border-radius: 3px;");
    return;
  }

  // 创建参数客户端（总是创建两个，但根据模式决定使用哪个）
  param_client_right_ = std::make_shared<rclcpp::AsyncParametersClient>(
      node_, buildNodeName("openarmx_right_hardware_params"));
  param_client_left_ = std::make_shared<rclcpp::AsyncParametersClient>(
      node_, buildNodeName("openarmx_left_hardware_params"));
  gripper_param_client_right_ = std::make_shared<rclcpp::AsyncParametersClient>(
      node_, buildNodeName("openarmx_right_gripper_hardware_params"));
  gripper_param_client_left_ = std::make_shared<rclcpp::AsyncParametersClient>(
      node_, buildNodeName("openarmx_left_gripper_hardware_params"));
  fpc_param_client_right_ = std::make_shared<rclcpp::AsyncParametersClient>(
      node_, buildNodeName("right_forward_position_controller"));
  fpc_param_client_left_ = std::make_shared<rclcpp::AsyncParametersClient>(
      node_, buildNodeName("left_forward_position_controller"));
  cart_param_client_right_ = std::make_shared<rclcpp::AsyncParametersClient>(
      node_, buildNodeName("right_cartesian_controller"));
  cart_param_client_left_ = std::make_shared<rclcpp::AsyncParametersClient>(
      node_, buildNodeName("left_cartesian_controller"));
  mit_jtc_param_client_right_ = std::make_shared<rclcpp::AsyncParametersClient>(
      node_, buildNodeName("right_mit_joint_trajectory_controller"));
  mit_jtc_param_client_left_ = std::make_shared<rclcpp::AsyncParametersClient>(
      node_, buildNodeName("left_mit_joint_trajectory_controller"));
  mit_ctc_param_client_right_ = std::make_shared<rclcpp::AsyncParametersClient>(
      node_, buildNodeName("right_mit_cartesian_trajectory_controller"));
  mit_ctc_param_client_left_ = std::make_shared<rclcpp::AsyncParametersClient>(
      node_, buildNodeName("left_mit_cartesian_trajectory_controller"));

  std::vector<std::string> sides;
  if (control_mode_ != 0) sides.push_back("left");
  if (control_mode_ != 1) sides.push_back("right");
  mode_monitor_->bind(node_, ros_namespace_, sides,
    [this](const MitAvailability &state) {
      const QString shown = state.displayText(english_);
      if (mode_label_->text() != shown) {
        mode_label_->setText(shown);
      }
      updateModeControls();
    });

  // GUI-thread polling stops once connected, preserving subsequent write results.
  if (connection_timer_) delete connection_timer_;
  connection_timer_ = new QTimer(this);
  status_has_custom_message_ = true;
  status_label_->setText(trUi(
    "状态: 正在连接参数服务；滑条显示待写入值，不代表当前增益。",
    "Status: Connecting parameter services; sliders show pending target gains."));
  connect(connection_timer_, &QTimer::timeout, this, [this]() {
    if (legacy_applying_) return;
    const bool right = fpc_param_client_right_->service_is_ready() ||
                       cart_param_client_right_->service_is_ready() ||
                       param_client_right_->service_is_ready();
    const bool left = fpc_param_client_left_->service_is_ready() ||
                      cart_param_client_left_->service_is_ready() ||
                      param_client_left_->service_is_ready();
    const bool connected = control_mode_ == 0 ? right : control_mode_ == 1 ? left : right && left;
    const QString text = connected
        ? trUi("状态: 参数服务已连接；点击应用时识别 FPC/旧硬件接口并核对生效状态。",
               "Status: Parameter services connected; click Apply to write and verify.")
        : trUi("状态: 等待参数服务；请检查控制栈、手臂选择和命名空间。",
               "Status: Waiting for parameter services; check control stack, arm, and namespace.");
    if (status_label_->text() != text) {
      status_label_->setText(text);
    }
    setStyleSheetIfChanged(status_label_, "background-color: #ffffcc; padding: 5px; border-radius: 3px;");
    if (connected) connection_timer_->stop();
  });
  connection_timer_->start(100);
  updateModeControls();

}

void KpKdPanel::onKpSliderChanged(int value)
{
  kp_slider_value_ = value;
  updateLabels();
}

void KpKdPanel::onKdSliderChanged(int value)
{
  kd_slider_value_ = value;
  updateLabels();
}

void KpKdPanel::onGripperKpSliderChanged(int value)
{
  gripper_kp_slider_value_ = value;
  updateLabels();
}

void KpKdPanel::onGripperKdSliderChanged(int value)
{
  gripper_kd_slider_value_ = value;
  updateLabels();
}

void KpKdPanel::updateLabels()
{
  // 显示手臂关节的百分比及各关节实际映射值 (Joint 1-7)
  std::stringstream kp_ss, kd_ss;
  kp_ss << kp_slider_value_ << "% | J1-4: " << std::fixed << std::setprecision(1)
        << mapSliderToMotorValue(kp_slider_value_, 0, true)
        << ", J5-7: " << mapSliderToMotorValue(kp_slider_value_, 4, true);

  kd_ss << kd_slider_value_ << "% | J1/2/4: " << std::fixed << std::setprecision(2)
        << mapSliderToMotorValue(kd_slider_value_, 0, false)
        << ", J3: " << mapSliderToMotorValue(kd_slider_value_, 2, false)
        << ", J5-7: " << mapSliderToMotorValue(kd_slider_value_, 4, false);

  kp_value_label_->setText(QString::fromStdString(kp_ss.str()));
  kd_value_label_->setText(QString::fromStdString(kd_ss.str()));

  // 显示夹爪的百分比及映射值 (Joint 8, OB00电机)
  double gripper_kp_value = mapSliderToMotorValue(gripper_kp_slider_value_, 7, true);
  double gripper_kd_value = mapSliderToMotorValue(gripper_kd_slider_value_, 7, false);

  gripper_kp_value_label_->setText(
      QString("%1% | %2").arg(gripper_kp_slider_value_).arg(gripper_kp_value, 0, 'f', 1));
  gripper_kd_value_label_->setText(
      QString("%1% | %2").arg(gripper_kd_slider_value_).arg(gripper_kd_value, 0, 'f', 2));
}

double KpKdPanel::mapSliderToMotorValue(int slider_value, size_t motor_index, bool is_kp)
{
  if (motor_index >= motor_types_.size()) {
    return 0.0;
  }

  const std::string & motor_type = motor_types_[motor_index];
  const auto & limits = motor_limits_[motor_type];
  const double min_val = is_kp ? limits.kp_min : limits.kd_min;
  const double max_val = is_kp ? limits.kp_max : limits.kd_max;
  const double nominal = is_kp ? nominal_kp_[motor_index] : nominal_kd_[motor_index];

  // 滑轨百分比映射（100% = 启动 YAML 默认值），并按硬件上限裁剪
  const double scaled = nominal * (static_cast<double>(slider_value) / 100.0);
  return std::clamp(scaled, min_val, max_val);
}

void KpKdPanel::onApplyClicked()
{
  if (legacy_applying_) return;
  if (!mode_monitor_ || !mode_monitor_->allowed()) {
    status_has_custom_message_ = true;
    status_label_->setText(trUi(
      "状态: 当前不是已确认的 MIT 模式，所有调参按钮已禁用。",
      "Status: MIT mode not confirmed; all gain controls are disabled."));
    updateModeControls();
    return;
  }
  if (!node_) {
    QMessageBox::warning(this, trUi("错误", "Error"), trUi("ROS节点未初始化", "ROS node not initialized"));
    return;
  }

  // 根据控制模式检查客户端是否就绪
  bool right_ready = (fpc_param_client_right_ && fpc_param_client_right_->service_is_ready()) ||
                     (param_client_right_ && param_client_right_->service_is_ready());
  bool left_ready = (fpc_param_client_left_ && fpc_param_client_left_->service_is_ready()) ||
                    (param_client_left_ && param_client_left_->service_is_ready());

  bool can_apply = false;
  if (control_mode_ == 0) {  // 仅右臂
    can_apply = right_ready;
  } else if (control_mode_ == 1) {  // 仅左臂
    can_apply = left_ready;
  } else {  // 双臂
    can_apply = (right_ready && left_ready);
  }

  if (!can_apply) {
    QMessageBox::warning(
      this,
      trUi("错误", "Error"),
      trUi("参数服务器未连接。\n\n请确保硬件节点正在运行并选择正确的手臂模式。",
           "Parameter server not connected.\n\nEnsure hardware nodes are running and arm selection is correct."));
    return;
  }

  applyKpKdValues();
}

void KpKdPanel::applyKpKdValues()
{
  legacy_applying_ = true;
  if (connection_timer_) connection_timer_->stop();
  apply_button_->setEnabled(false);
  // Keep the legacy sliders and mapping, but resolve gain ownership before
  // writing. APT FPC has a parameter service too, so service presence alone
  // cannot distinguish it from the enhanced MIT controller.
  using Clock = std::chrono::steady_clock;
  using Client = std::shared_ptr<rclcpp::AsyncParametersClient>;
  using GetFuture = std::shared_future<std::vector<rclcpp::Parameter>>;
  using SetFuture = std::shared_future<rcl_interfaces::msg::SetParametersResult>;
  struct Probe {
    std::string side;
    Client fpc, hardware;
    std::shared_future<rcl_interfaces::msg::ListParametersResult> listed;
    GetFuture result;
  };
  struct Target {
    QString name;
    Client client;
    std::vector<rclcpp::Parameter> requested;
    GetFuture read;
    SetFuture write;
  };
  struct Activity {
    std::string side;
    bool is_cartesian{false};
    std::vector<double> data;
    Clock::time_point received{};
  };
  struct Operation {
    int phase{-1};
    Clock::time_point deadline{Clock::now() + std::chrono::seconds(3)};
    Clock::time_point sent{};
    std::mutex activity_mutex;
    std::vector<Probe> probes;
    std::vector<Target> targets;
    std::vector<Activity> activity;
    std::vector<rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr> subscriptions;
    QStringList notes;
  };
  auto op = std::make_shared<Operation>();
  std::vector<rclcpp::Parameter> arm, hand;
  for (size_t i = 0; i < 7; ++i) {
    arm.emplace_back("kp_joint" + std::to_string(i + 1),
                     mapSliderToMotorValue(kp_slider_value_, i, true));
    arm.emplace_back("kd_joint" + std::to_string(i + 1),
                     mapSliderToMotorValue(kd_slider_value_, i, false));
  }
  hand.emplace_back("kp_joint8", mapSliderToMotorValue(gripper_kp_slider_value_, 7, true));
  hand.emplace_back("kd_joint8", mapSliderToMotorValue(gripper_kd_slider_value_, 7, false));

  const auto finish = [this](bool ok, const QString &message, bool effective) {
    legacy_applying_ = false;
    arm_selector_->setEnabled(true);
    namespace_input_->setEnabled(true);
    status_has_custom_message_ = true;
    status_label_->setText(trUi("状态: ", "Status: ") + message);
    status_label_->setWordWrap(true);
    setStyleSheetIfChanged(status_label_, QString("background-color: %1; padding: 5px; border-radius: 3px;")
        .arg(!ok ? "#ffcccc" : (effective ? "#ccffcc" : "#fff0bf")));
    RCLCPP_INFO(node_->get_logger(), "%s", message.toStdString().c_str());
    updateModeControls();
  };
  try {
    const auto names = node_->get_node_names();
    for (const std::string side : {"right", "left"}) {
      if ((control_mode_ == 0 && side == "left") ||
          (control_mode_ == 1 && side == "right")) continue;
      Probe p;
      p.side = side;
      const auto fpc_cli = side == "left" ? fpc_param_client_left_ : fpc_param_client_right_;
      const auto cart_cli = side == "left" ? cart_param_client_left_ : cart_param_client_right_;
      p.fpc = (fpc_cli && fpc_cli->service_is_ready()) ? fpc_cli
            : ((cart_cli && cart_cli->service_is_ready()) ? cart_cli : fpc_cli);
      p.hardware = side == "left" ? param_client_left_ : param_client_right_;
      if (p.fpc && p.fpc->service_is_ready()) {
        p.listed = p.fpc->list_parameters({}, 1);
      } else if (std::find(names.begin(), names.end(),
                          buildNodeName(side + "_forward_position_controller")) != names.end() ||
                 std::find(names.begin(), names.end(),
                          buildNodeName(side + "_cartesian_controller")) != names.end()) {
        throw std::runtime_error(side + " FPC/Cartesian 参数服务尚未就绪；未回退写入硬件参数");
      }
      op->probes.push_back(std::move(p));
    }
  } catch (const std::exception &e) {
    finish(false, QString::fromUtf8(e.what()), false);
    return;
  }
  legacy_applying_ = true;
  apply_button_->setEnabled(false);
  arm_selector_->setEnabled(false);
  namespace_input_->setEnabled(false);
  status_label_->setText("状态: 正在识别控制栈和参数归属…");
  setStyleSheetIfChanged(status_label_, "background-color: #ffffcc; padding: 5px; border-radius: 3px;");
  auto *timer = new QTimer(this);
  QPointer<KpKdPanel> self(this);
  connect(timer, &QTimer::timeout, this, [this, self, op, arm, hand, timer, finish]() {
    if (!self) return;
    const auto ready = [](const auto &f) {
      return f.valid() && f.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
    };
    const auto complete = [timer, &finish](bool ok, const QString &text, bool effective) {
      timer->stop();
      timer->deleteLater();
      finish(ok, text, effective);
    };
    try {
      if (Clock::now() > op->deadline) {
        if (op->phase == 5)
          complete(true, "配置已读回，但未确认活动控制器周期生效；请检查控制器运行状态。" +
                          op->notes.join("；"), false);
        else
          complete(false, "操作超时；若已发送写入，可能部分生效，请读回确认。", false);
        return;
      }
      if (op->phase == -1) {
        for (const auto &p : op->probes)
          if (p.listed.valid() && !ready(p.listed)) return;
        for (auto &p : op->probes) {
          if (!p.listed.valid()) continue;
          const auto names = p.listed.get().names;
          size_t found = 0;
          for (const std::string key : {"control_mode", "kp_joint1", "kd_joint1"})
            if (std::find(names.begin(), names.end(), key) != names.end()) ++found;
          if (found == 0) continue; // Official FPC has no MIT gain interface.
          if (found != 3) throw std::runtime_error("未知 FPC 增益接口；未回退写入硬件参数");
          p.result = p.fpc->get_parameters({"control_mode", "kp_joint1", "kd_joint1"});
        }
        op->phase = 0;
        op->deadline = Clock::now() + std::chrono::seconds(3);
      } else if (op->phase == 0) {
        for (const auto &p : op->probes)
          if (p.result.valid() && !ready(p.result)) return;
        const auto add_target = [&op](const Client &client,
            const std::vector<rclcpp::Parameter> &values, const QString &name) {
          if (!client || !client->service_is_ready())
            throw std::runtime_error((name + " 参数服务未连接；未发送写入").toStdString());
          Target t;
          t.name = name;
          t.client = client;
          t.requested = values;
          std::vector<std::string> keys;
          for (const auto &v : values) keys.push_back(v.get_name());
          t.read = client->get_parameters(keys);
          op->targets.push_back(std::move(t));
        };
        for (const auto &p : op->probes) {
          bool modern = false;
          if (p.result.valid()) {
            const auto params = p.result.get();
            if (params.size() != 3) throw std::runtime_error("FPC 参数识别结果不完整");
            modern = params[0].get_type() == rclcpp::ParameterType::PARAMETER_STRING &&
                     params[1].get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE &&
                     params[2].get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE;
            if (!modern && std::any_of(params.begin(), params.end(), [](const auto &v) {
                  return v.get_type() != rclcpp::ParameterType::PARAMETER_NOT_SET;
                })) throw std::runtime_error("未知 FPC 增益接口；未回退写入硬件参数");
            if (modern && params[0].as_string() != "mit")
              throw std::runtime_error(p.side + " 当前为 CSP/Speed，MIT Kp/Kd 不控制该模式；未写入");
          }
          const auto side = QString::fromStdString(p.side);
          const auto gripper_client = side == "left" ? gripper_param_client_left_ : gripper_param_client_right_;
          if (modern) {
            const auto fpc_cli = p.side == "left" ? fpc_param_client_left_ : fpc_param_client_right_;
            const auto cart_cli = p.side == "left" ? cart_param_client_left_ : cart_param_client_right_;
            const auto mit_jtc_cli = p.side == "left" ? mit_jtc_param_client_left_ : mit_jtc_param_client_right_;
            const auto mit_ctc_cli = p.side == "left" ? mit_ctc_param_client_left_ : mit_ctc_param_client_right_;
            const bool primary_is_fpc = (p.fpc == fpc_cli);
            add_target(p.fpc, arm, side + (primary_is_fpc ? " FPC J1-J7" : " Cartesian J1-J7"));
            const std::vector<std::pair<Client, QString>> extras = {
                {cart_cli, " Cartesian J1-J7"},
                {mit_jtc_cli, " MIT JTC J1-J7"},
                {mit_ctc_cli, " MIT CTC J1-J7"},
            };
            for (const auto &extra : extras) {
              if (extra.first && extra.first != p.fpc && extra.first->service_is_ready()) {
                add_target(extra.first, arm, side + extra.second);
              }
            }
            if (gripper_client && gripper_client->service_is_ready())
              add_target(gripper_client, hand, side + " gripper hardware J8");
            else op->notes << side + "：无 J8 独立夹爪硬件服务，已跳过夹爪（裸法兰或 Fake 可用）";
            op->activity.push_back({p.side, false, {}, {}});
            std::weak_ptr<Operation> weak = op;
            for (const auto &suffix : {"_forward_position_controller",
                                       "_mit_joint_trajectory_controller",
                                       "_mit_cartesian_trajectory_controller"}) {
              op->subscriptions.push_back(node_->create_subscription<std_msgs::msg::Float64MultiArray>(
                  buildNodeName(p.side + suffix) + "/state",
                  rclcpp::SensorDataQoS().keep_last(1),
                  [weak, side_name = p.side](std_msgs::msg::Float64MultiArray::SharedPtr msg) {
                    if (!msg || msg->data.size() < 59 || msg->data[0] != 1) return;
                    if (auto state = weak.lock()) {
                      std::lock_guard<std::mutex> lock(state->activity_mutex);
                      for (auto &a : state->activity) if (a.side == side_name) {
                        a.is_cartesian = false;
                        a.data = msg->data;
                        a.received = Clock::now();
                      }
                    }
                  }));
            }
            op->subscriptions.push_back(node_->create_subscription<std_msgs::msg::Float64MultiArray>(
                buildNodeName(p.side + "_cartesian_controller") + "/diagnostics",
                rclcpp::SensorDataQoS().keep_last(1),
                [weak, side_name = p.side](std_msgs::msg::Float64MultiArray::SharedPtr msg) {
                  if (!msg || msg->data.size() < 35 || msg->data[0] != 1) return;
                  if (auto state = weak.lock()) {
                    std::lock_guard<std::mutex> lock(state->activity_mutex);
                    for (auto &a : state->activity) if (a.side == side_name) {
                      a.is_cartesian = true;
                      a.data = msg->data;
                      a.received = Clock::now();
                    }
                  }
                }));
          } else {
            add_target(p.hardware, arm, side + " arm hardware J1-J7");
            if (gripper_client && gripper_client->service_is_ready())
              add_target(gripper_client, hand, side + " gripper hardware J8");
            op->notes << side + "：硬件参数已读回；未独立核验电机反馈";
          }
        }
        op->phase = 1;
      } else if (op->phase == 1 || op->phase == 4) {
        for (const auto &t : op->targets) if (!ready(t.read)) return;
        for (const auto &t : op->targets) {
          const auto actual = t.read.get();
          if (actual.size() != t.requested.size())
            throw std::runtime_error((t.name + " 读回数量不完整").toStdString());
          for (size_t i = 0; i < actual.size(); ++i) {
            if (actual[i].get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE ||
                !std::isfinite(actual[i].as_double()) ||
                (op->phase == 4 && std::abs(actual[i].as_double() - t.requested[i].as_double()) > 1e-8))
              throw std::runtime_error((t.name + " 参数类型或读回值不匹配：" +
                                       QString::fromStdString(t.requested[i].get_name())).toStdString());
          }
        }
        if (op->phase == 1) {
          if (!mode_monitor_ || !mode_monitor_->allowed())
            throw std::runtime_error("控制器模式已变化或未确认 MIT，取消尚未发送的增益写入");
          // Complete preflight on every target before modifying any node.
          op->sent = Clock::now();
          for (auto &t : op->targets) t.write = t.client->set_parameters_atomically(t.requested);
          op->phase = 3;
          op->deadline = Clock::now() + std::chrono::seconds(3);
          status_label_->setText("状态: 正在写入；手臂按实际控制栈选择 FPC/硬件，夹爪写硬件…");
        } else if (op->activity.empty()) {
          complete(true, "旧版参数已读回。" + op->notes.join("；") + "；未写 Flash。", false);
        } else {
          op->phase = 5;
          op->deadline = Clock::now() + std::chrono::seconds(2);
          status_label_->setText("状态: 配置已读回，正在核对控制周期实际增益…");
        }
      } else if (op->phase == 3) {
        for (const auto &t : op->targets) if (!ready(t.write)) return;
        QStringList failures;
        for (const auto &t : op->targets) {
          const auto r = t.write.get();
          if (!r.successful) failures << t.name + ": " + QString::fromStdString(r.reason);
        }
        if (!failures.empty())
          throw std::runtime_error(("部分写入失败，其他目标可能已生效：" + failures.join("；")).toStdString());
        for (auto &t : op->targets) {
          std::vector<std::string> keys;
          for (const auto &v : t.requested) keys.push_back(v.get_name());
          t.read = t.client->get_parameters(keys);
        }
        op->phase = 4;
        op->deadline = Clock::now() + std::chrono::seconds(3);
      } else if (op->phase == 5) {
        std::vector<Activity> snapshot;
        {
          std::lock_guard<std::mutex> lock(op->activity_mutex);
          snapshot = op->activity;
        }
        bool all_applied = true, full_override = false;
        for (const auto &a : snapshot) {
          if (a.received <= op->sent || Clock::now() - a.received > std::chrono::milliseconds(500)) {
            all_applied = false;
            continue;
          }
          if (a.is_cartesian) {
            if (a.data[20] != 0) throw std::runtime_error("活动模式已变化，无法确认 MIT 增益");
            for (size_t i = 0; i < 7; ++i)
              if (!std::isfinite(a.data[21 + i]) || !std::isfinite(a.data[28 + i]) ||
                  std::abs(a.data[21 + i] - arm[2 * i].as_double()) > 1e-8 ||
                  std::abs(a.data[28 + i] - arm[2 * i + 1].as_double()) > 1e-8)
                all_applied = false;
            continue;
          }
          if (a.data[1] != 0) throw std::runtime_error("活动模式已变化，无法确认 MIT 增益");
          if (a.data[2] > 0 && a.data[3] == 3) {
            full_override = true;
            continue;
          }
          for (size_t i = 0; i < 7; ++i)
            if (!std::isfinite(a.data[43 + i]) || !std::isfinite(a.data[50 + i]) ||
                std::abs(a.data[43 + i] - arm[2 * i].as_double()) > 1e-8 ||
                std::abs(a.data[50 + i] - arm[2 * i + 1].as_double()) > 1e-8)
              all_applied = false;
        }
        if (full_override) {
          complete(true, "配置已读回；MIT full 输入正使用消息中的 Kp/Kd，滑条配置在普通参考/保持时使用。未写 Flash。" +
                          op->notes.join("；"), false);
        } else if (all_applied) {
          complete(true, "手臂增益已在当前控制周期生效，配置读回一致；夹爪按硬件参数处理。未写 Flash。" +
                          op->notes.join("；"), op->notes.empty());
        }
      }
    } catch (const std::exception &e) {
      complete(false, QString::fromUtf8(e.what()), false);
    }
  });
  timer->start(30);
}

void KpKdPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);

  // 从配置加载百分比滑轨值（使用新键名，避免加载旧版 0-1000/0-100 刻度导致异常低增益）
  int kp_val, kd_val;
  if (config.mapGetInt("kp_scale_pct", &kp_val)) {
    kp_slider_->setValue(std::clamp(kp_val, 0, ARM_KP_SLIDER_MAX));
  }
  if (config.mapGetInt("kd_scale_pct", &kd_val)) {
    kd_slider_->setValue(std::clamp(kd_val, 0, ARM_KD_SLIDER_MAX));
  }

  // 从配置加载滑轨值 - 夹爪
  int gripper_kp_val, gripper_kd_val;
  if (config.mapGetInt("gripper_kp_scale_pct", &gripper_kp_val)) {
    gripper_kp_slider_->setValue(std::clamp(gripper_kp_val, 0, GRIPPER_KP_SLIDER_MAX));
  }
  if (config.mapGetInt("gripper_kd_scale_pct", &gripper_kd_val)) {
    gripper_kd_slider_->setValue(std::clamp(gripper_kd_val, 0, GRIPPER_KD_SLIDER_MAX));
  }

  // 加载控制模式
  int control_mode;
  if (config.mapGetInt("control_mode", &control_mode)) {
    control_mode_ = control_mode;
    if (arm_selector_ && control_mode >= 0 && control_mode < arm_selector_->count()) {
      arm_selector_->setCurrentIndex(control_mode);
    }
  }

  // 加载命名空间
  QString ns;
  if (config.mapGetString("ros_namespace", &ns)) {
    ros_namespace_ = ns.toStdString();
    if (namespace_input_) {
      namespace_input_->setText(ns);
    }
  }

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

void KpKdPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);

  // 保存百分比滑轨值 - 手臂关节
  config.mapSetValue("kp_scale_pct", kp_slider_value_);
  config.mapSetValue("kd_scale_pct", kd_slider_value_);

  // 保存百分比滑轨值 - 夹爪
  config.mapSetValue("gripper_kp_scale_pct", gripper_kp_slider_value_);
  config.mapSetValue("gripper_kd_scale_pct", gripper_kd_slider_value_);

  // 保存控制模式
  config.mapSetValue("control_mode", control_mode_);

  // 保存命名空间
  config.mapSetValue("ros_namespace", QString::fromStdString(ros_namespace_));
  config.mapSetValue("language", english_ ? "en" : "zh");
}

// 重置按钮槽函数实现
void KpKdPanel::onResetArmKp()
{
  kp_slider_->setValue(DEFAULT_ARM_KP);
  if (!legacy_applying_) {
    status_has_custom_message_ = true;
    status_label_->setText(trUi(
      "状态: 已恢复机械臂 Kp 默认滑条值，点击应用生效",
      "Status: Arm Kp reset to default; click Apply to take effect"));
    setStyleSheetIfChanged(status_label_, "background-color: #e0f2fe; color: #0369a1; padding: 5px; border-radius: 3px;");
  }
  if (node_) {
    RCLCPP_INFO(node_->get_logger(), "手臂KP值已恢复默认: %d", DEFAULT_ARM_KP);
  }
}

void KpKdPanel::onResetArmKd()
{
  kd_slider_->setValue(DEFAULT_ARM_KD);
  if (!legacy_applying_) {
    status_has_custom_message_ = true;
    status_label_->setText(trUi(
      "状态: 已恢复机械臂 Kd 默认滑条值，点击应用生效",
      "Status: Arm Kd reset to default; click Apply to take effect"));
    setStyleSheetIfChanged(status_label_, "background-color: #e0f2fe; color: #0369a1; padding: 5px; border-radius: 3px;");
  }
  if (node_) {
    RCLCPP_INFO(node_->get_logger(), "手臂KD值已恢复默认: %d", DEFAULT_ARM_KD);
  }
}

void KpKdPanel::onResetGripperKp()
{
  gripper_kp_slider_->setValue(DEFAULT_GRIPPER_KP);
  if (!legacy_applying_) {
    status_has_custom_message_ = true;
    status_label_->setText(trUi(
      "状态: 已恢复夹爪 Kp 默认滑条值，点击应用生效",
      "Status: Gripper Kp reset to default; click Apply to take effect"));
    setStyleSheetIfChanged(status_label_, "background-color: #e0f2fe; color: #0369a1; padding: 5px; border-radius: 3px;");
  }
  if (node_) {
    RCLCPP_INFO(node_->get_logger(), "夹爪KP值已恢复默认: %d", DEFAULT_GRIPPER_KP);
  }
}

void KpKdPanel::onResetGripperKd()
{
  gripper_kd_slider_->setValue(DEFAULT_GRIPPER_KD);
  if (!legacy_applying_) {
    status_has_custom_message_ = true;
    status_label_->setText(trUi(
      "状态: 已恢复夹爪 Kd 默认滑条值，点击应用生效",
      "Status: Gripper Kd reset to default; click Apply to take effect"));
    setStyleSheetIfChanged(status_label_, "background-color: #e0f2fe; color: #0369a1; padding: 5px; border-radius: 3px;");
  }
  if (node_) {
    RCLCPP_INFO(node_->get_logger(), "夹爪KD值已恢复默认: %d", DEFAULT_GRIPPER_KD);
  }
}

void KpKdPanel::onArmSelectionChanged(int /*index*/)
{
  if (!arm_selector_) return;

  // 获取控制模式
  control_mode_ = arm_selector_->currentData().toInt();

  const char* mode_name[] = {"右臂", "左臂", "双臂"};
  RCLCPP_INFO(rclcpp::get_logger("KpKdPanel"),
              "手臂选择已更改: %s",
              mode_name[control_mode_]);

  // 重新设置ROS连接
  if (node_) {
    setupRos();
  }
}

std::string KpKdPanel::buildNodeName(const std::string & base_name) const
{
  if (ros_namespace_.empty()) {
    return "/" + base_name;
  }
  std::string ns = ros_namespace_;
  if (ns.front() != '/') ns = "/" + ns;
  if (ns.back() == '/') ns.pop_back();
  return ns + "/" + base_name;
}

void KpKdPanel::onNamespaceChanged(const QString & text)
{
  const std::string next_ns = text.trimmed().toStdString();
  if (next_ns == ros_namespace_) {
    return;
  }
  ros_namespace_ = next_ns;
  if (node_) {
    setupRos();
  }
}

} // namespace openarmx_kp_kd_panel

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(openarmx_kp_kd_panel::KpKdPanel, rviz_common::Panel)
