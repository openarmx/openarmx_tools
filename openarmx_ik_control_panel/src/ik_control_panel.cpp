// Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International
//
// Copyright (c) 2026 Chengdu Changshu Robot Co., Ltd.
// https://www.openarmx.com
//
// This work is licensed under the Creative Commons Attribution-NonCommercial-ShareAlike
// 4.0 International License (CC BY-NC-SA 4.0).

#include "openarmx_ik_control_panel/ik_control_panel.hpp"

#include <pluginlib/class_list_macros.hpp>

#include <QFrame>
#include <QHBoxLayout>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QTimer>
#include <QVBoxLayout>

namespace openarmx_ik_control_panel
{

namespace
{
constexpr const char * kPanelButtonQss =
  "QPushButton { padding: 4px 8px; border: 1px solid #cbd5e1; border-radius: 4px; "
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

void setStyleSheetIfChanged(QWidget * widget, const QString & css)
{
  if (widget && widget->styleSheet() != css) {
    widget->setStyleSheet(css);
  }
}
}  // namespace

IkControlPanel::IkControlPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  createLayout();
}

IkControlPanel::~IkControlPanel()
{
  if (ros_timer_) {
    ros_timer_->stop();
  }
  if (executor_ && node_ && rclcpp::ok()) {
    executor_->remove_node(node_);
  }
  executor_.reset();
  enable_pub_.reset();
  node_.reset();
}

void IkControlPanel::onInitialize()
{
  node_ = std::make_shared<rclcpp::Node>("openarmx_ik_control_panel_node");
  rclcpp::QoS qos(1);
  qos.transient_local().reliable();
  enable_pub_ = node_->create_publisher<std_msgs::msg::Bool>(
    "openarmx_teleop_vr/ik_enable_override", qos);

  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);

  ros_timer_ = new QTimer(this);
  connect(ros_timer_, &QTimer::timeout, this, [this]() {
    if (executor_ && rclcpp::ok()) {
      executor_->spin_some();
    }
  });
  ros_timer_->start(100);  // Gentle 10 Hz persistent executor

  publishState();
}

void IkControlPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  QString lang;
  if (config.mapGetString("language", &lang)) {
    english_ = (lang.compare("en", Qt::CaseInsensitive) == 0);
    if (lang_button_) {
      QSignalBlocker blocker(lang_button_);
      lang_button_->setChecked(english_);
    }
    applyLanguage();
  }
  // Safety: never auto-enable IK override from a saved .rviz layout on startup.
  setEnabledState(false);
}

void IkControlPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue("ik_enabled", ik_enabled_);
  config.mapSetValue("language", english_ ? "en" : "zh");
}

QString IkControlPanel::trUi(const char * zh, const char * en) const
{
  return english_ ? QString::fromUtf8(en) : QString::fromUtf8(zh);
}

void IkControlPanel::createLayout()
{
  setStyleSheet(QString::fromUtf8(kPanelButtonQss));

  auto * main_layout = new QVBoxLayout;
  main_layout->setSpacing(10);
  main_layout->setContentsMargins(8, 8, 8, 8);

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

  auto * row_layout = new QHBoxLayout;
  row_layout->setSpacing(10);

  indicator_label_ = new QLabel;
  indicator_label_->setFixedSize(24, 24);
  row_layout->addWidget(indicator_label_);

  toggle_button_ = new QPushButton;
  toggle_button_->setMinimumHeight(42);
  toggle_button_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  row_layout->addWidget(toggle_button_, 1);

  main_layout->addLayout(row_layout);

  status_label_ = new QLabel;
  status_label_->setAlignment(Qt::AlignCenter);
  status_label_->setWordWrap(true);
  main_layout->addWidget(status_label_);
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

  connect(toggle_button_, &QPushButton::clicked, this, &IkControlPanel::onToggleClicked);
  connect(lang_button_, &QToolButton::toggled, this, [this](bool checked) {
    if (english_ != checked) {
      english_ = checked;
      applyLanguage();
      Q_EMIT configChanged();
    }
  });

  applyLanguage();
}

void IkControlPanel::applyLanguage()
{
  if (title_label_) {
    title_label_->setText(trUi("<h3>OpenArmX IK 控制</h3>", "<h3>OpenArmX IK Control</h3>"));
  }
  if (lang_button_) {
    lang_button_->setToolTip(trUi(
      "当前：中文（点击切换为英文）",
      "Current: English (Click for Chinese)"));
  }
  updateUi();
}

void IkControlPanel::onToggleClicked()
{
  setEnabledState(!ik_enabled_);
}

void IkControlPanel::setEnabledState(bool enabled)
{
  ik_enabled_ = enabled;
  updateUi();
  publishState();
}

void IkControlPanel::publishState()
{
  if (!enable_pub_) {
    return;
  }
  std_msgs::msg::Bool msg;
  msg.data = ik_enabled_;
  enable_pub_->publish(msg);
}

void IkControlPanel::updateUi()
{
  if (!toggle_button_ || !indicator_label_ || !status_label_) {
    return;
  }

  if (ik_enabled_) {
    toggle_button_->setText(trUi("ik逆解结束", "Stop IK Override"));
    setStyleSheetIfChanged(
      toggle_button_,
      "QPushButton { background-color: #2e7d32; color: white; font-weight: bold; "
      "font-size: 16px; border-radius: 5px; border: 1px solid #1b5e20; padding: 6px 10px; }"
      "QPushButton:hover { background-color: #256628; }"
      "QPushButton:pressed { background-color: #1b4d1e; }"
      "QPushButton:disabled { background-color: #d1d5db; color: #6b7280; border-color: #cbd5e1; }");
    setStyleSheetIfChanged(
      indicator_label_,
      "background-color: #18c24a; border-radius: 12px; border: 2px solid #0c7a2b;");
    status_label_->setText(trUi("IK 强制使能：开启 (ON)", "IK override: ON"));
    setStyleSheetIfChanged(
      status_label_,
      "padding: 6px; background-color: #d4edda; color: #155724; border-radius: 4px;");
  } else {
    toggle_button_->setText(trUi("ik逆解开始", "Start IK Override"));
    setStyleSheetIfChanged(
      toggle_button_,
      "QPushButton { background-color: #b71c1c; color: white; font-weight: bold; "
      "font-size: 16px; border-radius: 5px; border: 1px solid #7f1d1d; padding: 6px 10px; }"
      "QPushButton:hover { background-color: #991b1b; }"
      "QPushButton:pressed { background-color: #7f1d1d; }"
      "QPushButton:disabled { background-color: #d1d5db; color: #6b7280; border-color: #cbd5e1; }");
    setStyleSheetIfChanged(
      indicator_label_,
      "background-color: #d71920; border-radius: 12px; border: 2px solid #8f1014;");
    status_label_->setText(trUi("IK 强制使能：关闭 (OFF)", "IK override: OFF"));
    setStyleSheetIfChanged(
      status_label_,
      "padding: 6px; background-color: #f8d7da; color: #721c24; border-radius: 4px;");
  }
}

}  // namespace openarmx_ik_control_panel

PLUGINLIB_EXPORT_CLASS(openarmx_ik_control_panel::IkControlPanel, rviz_common::Panel)
