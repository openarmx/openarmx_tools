#include "openarmx_joint_slider_panel/joint_slider_panel.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <QComboBox>
#include <QFontDatabase>
#include <QFontMetrics>
#include <QFrame>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QMetaObject>
#include <QPointer>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QTimer>
#include <QVBoxLayout>
#include <kdl_parser/kdl_parser.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/parameter_client.hpp>
#include <urdf/model.h>

using namespace std::chrono_literals;

namespace openarmx_joint_slider_panel {

namespace {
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
}  // namespace

JointSliderPanel::JointSliderPanel(QWidget *parent) : rviz_common::Panel(parent) {
  setupUi();
}

JointSliderPanel::~JointSliderPanel() {
  if (ros_spin_timer_) {
    ros_spin_timer_->stop();
  }
  if (status_timer_) {
    status_timer_->stop();
  }
  if (preview_send_timer_) {
    preview_send_timer_->stop();
  }
  if (preview_publish_timer_) {
    preview_publish_timer_->stop();
  }
  stopCommandWorker();
  async_param_clients_.clear();
  if (executor_ && node_ && rclcpp::ok()) {
    executor_->remove_node(node_);
  }
  executor_.reset();
  node_.reset();
}

QString JointSliderPanel::trUi(const char *zh, const char *en) const {
  return english_ ? QString::fromUtf8(en) : QString::fromUtf8(zh);
}

void JointSliderPanel::setupUi() {
  setStyleSheet(QString::fromUtf8(kPanelButtonQss));

  auto *root_layout = new QVBoxLayout;
  root_layout->setContentsMargins(6, 6, 6, 6);
  root_layout->setSpacing(6);

  auto *header_row = new QHBoxLayout;
  header_row->setSpacing(6);
  title_label_ = new QLabel;
  title_label_->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);
  title_label_->setWordWrap(true);
  header_row->addWidget(title_label_, 1);

  lang_button_ = new QToolButton;
  lang_button_->setObjectName("lang_toggle_button");
  lang_button_->setText("CN/EN");
  lang_button_->setCheckable(true);
  lang_button_->setChecked(english_);
  lang_button_->setFixedHeight(24);
  lang_button_->setMinimumWidth(48);
  lang_button_->setCursor(Qt::PointingHandCursor);
  lang_button_->setStyleSheet(QString::fromUtf8(kLangButtonQss));
  header_row->addWidget(lang_button_);
  root_layout->addLayout(header_row);

  auto *mode_row = new QHBoxLayout;
  mode_label_ = new QLabel;
  mode_row->addWidget(mode_label_);
  end_effector_mode_combo_ = new QComboBox;
  end_effector_mode_combo_->addItem("夹爪模式", static_cast<int>(EndEffectorMode::Gripper));
  end_effector_mode_combo_->addItem("手部模式 (O6)", static_cast<int>(EndEffectorMode::Hand));
  mode_row->addWidget(end_effector_mode_combo_, 1);
  root_layout->addLayout(mode_row);

  auto *scroll_area = new QScrollArea;
  scroll_area->setWidgetResizable(true);
  scroll_area->setFrameShape(QFrame::NoFrame);
  scroll_area->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  auto *scroll_content = new QWidget;
  auto *scroll_layout = new QVBoxLayout;
  scroll_layout->setContentsMargins(2, 2, 2, 2);
  scroll_layout->setSpacing(6);

  left_group_ = new QGroupBox;
  auto *left_layout = new QVBoxLayout;
  left_layout->setContentsMargins(6, 8, 6, 8);
  left_layout->setSpacing(2);
  for (size_t i = 0; i < left_arm_sliders_.size(); ++i) {
    const QString name = QString("左关节 %1").arg(static_cast<int>(i + 1));
    left_arm_sliders_[i] = createJointSliderRow(name, left_layout, false, 0.0);
  }
  left_gripper_slider_ = createJointSliderRow("左夹爪 (mm)", left_layout, true, 0.0);
  left_group_->setLayout(left_layout);
  scroll_layout->addWidget(left_group_);

  right_group_ = new QGroupBox;
  auto *right_layout = new QVBoxLayout;
  right_layout->setContentsMargins(6, 8, 6, 8);
  right_layout->setSpacing(2);
  for (size_t i = 0; i < right_arm_sliders_.size(); ++i) {
    const QString name = QString("右关节 %1").arg(static_cast<int>(i + 1));
    right_arm_sliders_[i] = createJointSliderRow(name, right_layout, false, 0.0);
  }
  right_gripper_slider_ = createJointSliderRow("右夹爪 (mm)", right_layout, true, 0.0);
  right_group_->setLayout(right_layout);
  scroll_layout->addWidget(right_group_);

  hand_control_group_ = new QGroupBox;
  auto *hand_layout = new QVBoxLayout;
  hand_layout->setContentsMargins(6, 8, 6, 8);
  hand_layout->setSpacing(4);
  auto *hand_button_row = new QHBoxLayout;
  o6_open_button_ = new QPushButton;
  o6_close_button_ = new QPushButton;
  hand_button_row->addWidget(o6_open_button_);
  hand_button_row->addWidget(o6_close_button_);
  hand_layout->addLayout(hand_button_row);

  left_o6_group_ = new QGroupBox;
  auto *left_o6_layout = new QVBoxLayout;
  left_o6_layout->setContentsMargins(6, 8, 6, 8);
  left_o6_layout->setSpacing(2);
  for (size_t i = 0; i < left_o6_sliders_.size(); ++i) {
    left_o6_sliders_[i] = createO6SliderRow(
        QString("左 %1").arg(QString::fromStdString(o6_joint_names_[i])),
        left_o6_layout,
        o6_open_pose_[i]);
  }
  left_o6_group_->setLayout(left_o6_layout);
  hand_layout->addWidget(left_o6_group_);

  right_o6_group_ = new QGroupBox;
  auto *right_o6_layout = new QVBoxLayout;
  right_o6_layout->setContentsMargins(6, 8, 6, 8);
  right_o6_layout->setSpacing(2);
  for (size_t i = 0; i < right_o6_sliders_.size(); ++i) {
    right_o6_sliders_[i] = createO6SliderRow(
        QString("右 %1").arg(QString::fromStdString(o6_joint_names_[i])),
        right_o6_layout,
        o6_open_pose_[i]);
  }
  right_o6_group_->setLayout(right_o6_layout);
  hand_layout->addWidget(right_o6_group_);
  hand_control_group_->setLayout(hand_layout);
  scroll_layout->addWidget(hand_control_group_);

  scroll_layout->addStretch();
  scroll_content->setLayout(scroll_layout);
  scroll_area->setWidget(scroll_content);
  root_layout->addWidget(scroll_area, 1);

  auto *button_row = new QHBoxLayout;
  hands_up_button_ = new QPushButton("Hands Up");
  home_button_ = new QPushButton;

  button_row->addWidget(hands_up_button_);
  button_row->addWidget(home_button_);
  root_layout->addLayout(button_row);

  auto *joint_step_row = new QHBoxLayout;
  joint_step_row->setSpacing(6);
  joint_step_label_ = new QLabel;
  joint_step_row->addWidget(joint_step_label_);
  joint_step_slider_ = new QSlider(Qt::Horizontal);
  joint_step_slider_->setRange(1, 200);  // 0.001~0.200 rad per cycle
  joint_step_slider_->setValue(joint_step_mrad_);
  joint_step_slider_->setTickInterval(10);
  joint_step_slider_->setTickPosition(QSlider::TicksBelow);
  joint_step_value_label_ = new QLabel(QString("%1 mrad").arg(joint_step_mrad_));
  joint_step_value_label_->setMinimumWidth(68);
  joint_step_value_label_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  joint_step_row->addWidget(joint_step_slider_, 1);
  joint_step_row->addWidget(joint_step_value_label_);
  root_layout->addLayout(joint_step_row);

  gripper_step_widget_ = new QWidget;
  auto *gripper_step_row = new QHBoxLayout(gripper_step_widget_);
  gripper_step_row->setContentsMargins(0, 0, 0, 0);
  gripper_step_row->setSpacing(6);
  gripper_step_label_ = new QLabel;
  gripper_step_row->addWidget(gripper_step_label_);
  gripper_step_slider_ = new QSlider(Qt::Horizontal);
  gripper_step_slider_->setRange(1, 100);  // 0.1~10.0 mm per cycle
  gripper_step_slider_->setValue(gripper_step_tenth_mm_);
  gripper_step_slider_->setTickInterval(5);
  gripper_step_slider_->setTickPosition(QSlider::TicksBelow);
  gripper_step_value_label_ = new QLabel(
      QString("%1 mm").arg(static_cast<double>(gripper_step_tenth_mm_) / 10.0, 0, 'f', 1));
  gripper_step_value_label_->setMinimumWidth(68);
  gripper_step_value_label_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  gripper_step_row->addWidget(gripper_step_slider_, 1);
  gripper_step_row->addWidget(gripper_step_value_label_);
  root_layout->addWidget(gripper_step_widget_);

  status_label_ = new QLabel;
  status_label_->setWordWrap(true);
  status_label_->setStyleSheet("background-color: #f0f0f0; padding: 6px; border-radius: 4px;");
  root_layout->addWidget(status_label_);

  setLayout(root_layout);

  connect(hands_up_button_, &QPushButton::clicked, this, &JointSliderPanel::onHandsUpClicked);
  connect(home_button_, &QPushButton::clicked, this, &JointSliderPanel::onHomeClicked);
  connect(end_effector_mode_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
          this, &JointSliderPanel::onEndEffectorModeChanged);
  connect(o6_open_button_, &QPushButton::clicked, this, &JointSliderPanel::setO6OpenPose);
  connect(o6_close_button_, &QPushButton::clicked, this, &JointSliderPanel::setO6ClosedPose);
  connect(joint_step_slider_, &QSlider::valueChanged, this, &JointSliderPanel::onJointStepSliderChanged);
  connect(gripper_step_slider_, &QSlider::valueChanged, this,
          &JointSliderPanel::onGripperStepSliderChanged);
  connect(lang_button_, &QToolButton::toggled, this, [this](bool checked) {
    if (english_ != checked) {
      english_ = checked;
      applyLanguage();
      Q_EMIT configChanged();
    }
  });

  applyLanguage();
}

void JointSliderPanel::applyLanguage() {
  if (title_label_) {
    title_label_->setText(trUi("<h3>OpenArmX 关节滑块面板</h3>", "<h3>OpenArmX Joint Slider Panel</h3>"));
  }
  if (lang_button_) {
    lang_button_->setToolTip(trUi(
        "当前：中文（点击切换为英文）",
        "Current: English (Click for Chinese)"));
  }
  if (mode_label_) mode_label_->setText(trUi("末端模式:", "End-Effector:"));
  if (end_effector_mode_combo_) {
    QSignalBlocker blocker(end_effector_mode_combo_);
    end_effector_mode_combo_->setItemText(0, trUi("夹爪模式", "Gripper Mode"));
    end_effector_mode_combo_->setItemText(1, trUi("手部模式 (O6)", "Hand Mode (O6)"));
  }
  for (size_t i = 0; i < left_arm_sliders_.size(); ++i) {
    if (left_arm_sliders_[i].name_label) {
      left_arm_sliders_[i].name_label->setText(
          trUi("左关节 %1", "Left J%1").arg(static_cast<int>(i + 1)));
    }
  }
  if (left_gripper_slider_.name_label) {
    left_gripper_slider_.name_label->setText(trUi("左夹爪 (mm)", "Left Gripper"));
  }
  for (size_t i = 0; i < right_arm_sliders_.size(); ++i) {
    if (right_arm_sliders_[i].name_label) {
      right_arm_sliders_[i].name_label->setText(
          trUi("右关节 %1", "Right J%1").arg(static_cast<int>(i + 1)));
    }
  }
  if (right_gripper_slider_.name_label) {
    right_gripper_slider_.name_label->setText(trUi("右夹爪 (mm)", "Right Gripper"));
  }
  if (hand_control_group_) {
    hand_control_group_->setTitle(trUi("O6 手部控制 (0-255)", "O6 Hand Control (0-255)"));
  }
  if (o6_open_button_) o6_open_button_->setText(trUi("O6 张开", "O6 Open"));
  if (o6_close_button_) o6_close_button_->setText(trUi("O6 握拳", "O6 Close"));
  if (left_o6_group_) left_o6_group_->setTitle(trUi("左 O6 手", "Left O6 Hand"));
  if (right_o6_group_) right_o6_group_->setTitle(trUi("右 O6 手", "Right O6 Hand"));
  for (size_t i = 0; i < left_o6_sliders_.size(); ++i) {
    if (left_o6_sliders_[i].name_label) {
      left_o6_sliders_[i].name_label->setText(
          trUi("左 %1", "L %1").arg(QString::fromStdString(o6_joint_names_[i])));
    }
  }
  for (size_t i = 0; i < right_o6_sliders_.size(); ++i) {
    if (right_o6_sliders_[i].name_label) {
      right_o6_sliders_[i].name_label->setText(
          trUi("右 %1", "R %1").arg(QString::fromStdString(o6_joint_names_[i])));
    }
  }
  if (hands_up_button_) hands_up_button_->setText("Hands Up");
  if (home_button_) home_button_->setText(trUi("Home 回零", "Home"));
  if (joint_step_label_) joint_step_label_->setText(trUi("关节步长:", "Joint Step:"));
  if (gripper_step_label_) gripper_step_label_->setText(trUi("夹爪步长:", "Gripper Step:"));
  updateEndEffectorModeUi();
  if (node_) {
    updateStatusText();
  } else if (status_label_) {
    status_label_->setText(trUi("状态: 等待初始化...", "Status: Waiting for initialization..."));
  }
}

JointSliderPanel::SliderBinding JointSliderPanel::createJointSliderRow(const QString &title,
                                                                       QVBoxLayout *parent_layout,
                                                                       bool is_gripper,
                                                                       double init_value) {
  auto *row_layout = new QHBoxLayout;
  row_layout->setContentsMargins(0, 2, 0, 2);
  row_layout->setSpacing(6);
  auto *name_label = new QLabel(title);
  name_label->setMinimumWidth(84);

  auto *slider = new QSlider(Qt::Horizontal);
  slider->setMinimumWidth(50);
  slider->setTickPosition(QSlider::TicksBelow);

  if (is_gripper) {
    slider->setRange(kGripperSliderMinMm, kGripperSliderMaxMm);
    slider->setTickInterval(2);
    slider->setValue(static_cast<int>(std::round(init_value * 1000.0)));
  } else {
    slider->setRange(kArmSliderMin, kArmSliderMax);
    slider->setTickInterval(300);
    slider->setValue(static_cast<int>(std::round(init_value * kArmSliderScale)));
  }

  auto *value_label = new QLabel;
  value_label->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  value_label->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Preferred);

  // Use monospaced digits and fixed label width to avoid layout jitter while dragging.
  auto mono_font = QFontDatabase::systemFont(QFontDatabase::FixedFont);
  value_label->setFont(mono_font);
  QFontMetrics fm(mono_font);
  if (is_gripper) {
    const int width = fm.horizontalAdvance("00 mm (0.044 m)") + 8;
    value_label->setFixedWidth(width);
  } else {
    const int width = fm.horizontalAdvance("+000.0°") + 8;
    value_label->setFixedWidth(width);
  }

  row_layout->addWidget(name_label);
  row_layout->addWidget(slider, 1);
  row_layout->addWidget(value_label);

  auto *row_widget = new QWidget;
  row_widget->setLayout(row_layout);
  parent_layout->addWidget(row_widget);

  SliderBinding binding;
  binding.row_widget = row_widget;
  binding.name_label = name_label;
  binding.slider = slider;
  binding.value_label = value_label;
  binding.is_gripper = is_gripper;

  connect(slider, &QSlider::valueChanged, this, [this, binding](int) {
    updateSliderLabel(binding);
    if (!suppress_slider_events_) {
      updateDesiredTargetFromSliders();
    }
  });
  connect(slider, &QSlider::sliderPressed, this, [this]() { slider_interacting_ = true; });
  connect(slider, &QSlider::sliderReleased, this, [this]() { slider_interacting_ = false; });

  updateSliderLabel(binding);
  return binding;
}

JointSliderPanel::SliderBinding JointSliderPanel::createO6SliderRow(
    const QString &title, QVBoxLayout *parent_layout, int init_value) {
  auto *row_layout = new QHBoxLayout;
  row_layout->setContentsMargins(0, 2, 0, 2);
  row_layout->setSpacing(6);
  auto *name_label = new QLabel(title);
  name_label->setMinimumWidth(120);

  auto *slider = new QSlider(Qt::Horizontal);
  slider->setMinimumWidth(50);
  slider->setRange(kO6SliderMin, kO6SliderMax);
  slider->setTickInterval(25);
  slider->setTickPosition(QSlider::TicksBelow);
  slider->setValue(std::clamp(init_value, kO6SliderMin, kO6SliderMax));

  auto *value_label = new QLabel;
  value_label->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  value_label->setFixedWidth(40);

  row_layout->addWidget(name_label);
  row_layout->addWidget(slider, 1);
  row_layout->addWidget(value_label);

  auto *row_widget = new QWidget;
  row_widget->setLayout(row_layout);
  parent_layout->addWidget(row_widget);

  SliderBinding binding;
  binding.row_widget = row_widget;
  binding.name_label = name_label;
  binding.slider = slider;
  binding.value_label = value_label;
  binding.is_o6 = true;

  connect(slider, &QSlider::valueChanged, this, [this, binding](int) {
    updateSliderLabel(binding);
    if (!suppress_o6_events_ && shouldUseHandMode()) {
      publishO6Commands();
    }
  });

  updateSliderLabel(binding);
  return binding;
}

void JointSliderPanel::updateSliderLabel(const SliderBinding &binding) {
  if (!binding.slider || !binding.value_label) {
    return;
  }

  if (binding.is_o6) {
    binding.value_label->setText(QString::number(binding.slider->value()));
  } else if (binding.is_gripper) {
    const int mm = binding.slider->value();
    const double meters = static_cast<double>(mm) / 1000.0;
    binding.value_label->setText(QString::asprintf("%02d mm (%0.3f m)", mm, meters));
  } else {
    const double rad = static_cast<double>(binding.slider->value()) / static_cast<double>(kArmSliderScale);
    const double deg = rad * 57.29577951308232;
    binding.value_label->setText(QString::asprintf("%+0.1f°", deg));
  }
}

void JointSliderPanel::applyDefaultSliderRanges() {
  for (auto &binding : left_arm_sliders_) {
    binding.slider->setRange(kArmSliderMin, kArmSliderMax);
    updateSliderLabel(binding);
  }
  for (auto &binding : right_arm_sliders_) {
    binding.slider->setRange(kArmSliderMin, kArmSliderMax);
    updateSliderLabel(binding);
  }

  left_gripper_slider_.slider->setRange(kGripperSliderMinMm, kGripperSliderMaxMm);
  right_gripper_slider_.slider->setRange(kGripperSliderMinMm, kGripperSliderMaxMm);
  updateSliderLabel(left_gripper_slider_);
  updateSliderLabel(right_gripper_slider_);
}

bool JointSliderPanel::applyUrdfJointLimits(const std::string &urdf_xml) {
  urdf::Model model;
  if (!model.initString(urdf_xml)) {
    return false;
  }

  auto apply_arm_joint_limit = [this, &model](SliderBinding &binding, const std::string &joint_name) {
    auto joint = model.getJoint(joint_name);
    if (!joint || !joint->limits) {
      return false;
    }
    const double lower = joint->limits->lower;
    const double upper = joint->limits->upper;
    int min_raw = static_cast<int>(std::lround(lower * kArmSliderScale));
    int max_raw = static_cast<int>(std::lround(upper * kArmSliderScale));
    if (min_raw > max_raw) {
      std::swap(min_raw, max_raw);
    }
    if (min_raw == max_raw) {
      max_raw += 1;
    }
    binding.slider->setRange(min_raw, max_raw);
    return true;
  };

  auto apply_gripper_joint_limit = [this, &model](SliderBinding &binding, const std::string &joint_name) {
    auto joint = model.getJoint(joint_name);
    if (!joint || !joint->limits) {
      return false;
    }
    const double lower = joint->limits->lower;
    const double upper = joint->limits->upper;
    int min_mm = static_cast<int>(std::lround(lower * 1000.0));
    int max_mm = static_cast<int>(std::lround(upper * 1000.0));
    if (min_mm > max_mm) {
      std::swap(min_mm, max_mm);
    }
    if (min_mm == max_mm) {
      max_mm += 1;
    }
    binding.slider->setRange(min_mm, max_mm);
    return true;
  };

  bool all_ok = true;
  for (size_t i = 0; i < left_arm_sliders_.size(); ++i) {
    all_ok = apply_arm_joint_limit(left_arm_sliders_[i], left_arm_joint_names_[i]) && all_ok;
  }
  for (size_t i = 0; i < right_arm_sliders_.size(); ++i) {
    all_ok = apply_arm_joint_limit(right_arm_sliders_[i], right_arm_joint_names_[i]) && all_ok;
  }

  if (shouldUseGripperMode()) {
    all_ok = apply_gripper_joint_limit(left_gripper_slider_, left_gripper_joint_name_) && all_ok;
    all_ok = apply_gripper_joint_limit(right_gripper_slider_, right_gripper_joint_name_) && all_ok;
  }

  for (const auto &binding : left_arm_sliders_) {
    updateSliderLabel(binding);
  }
  for (const auto &binding : right_arm_sliders_) {
    updateSliderLabel(binding);
  }
  updateSliderLabel(left_gripper_slider_);
  updateSliderLabel(right_gripper_slider_);

  return all_ok;
}

bool JointSliderPanel::shouldUseGripperMode() const {
  return end_effector_mode_.load() == EndEffectorMode::Gripper;
}

bool JointSliderPanel::shouldUseHandMode() const {
  return end_effector_mode_.load() == EndEffectorMode::Hand;
}

void JointSliderPanel::onEndEffectorModeChanged(int index) {
  if (!end_effector_mode_combo_) {
    return;
  }
  const int raw_mode = end_effector_mode_combo_->itemData(index).toInt();
  end_effector_mode_.store(
      raw_mode == static_cast<int>(EndEffectorMode::Hand)
          ? EndEffectorMode::Hand
          : EndEffectorMode::Gripper);
  updateEndEffectorModeUi();

  // Keep arm command_target_ intact so switching end-effector mode does not
  // abort an in-progress arm motion; only re-sync gripper target if switching back.
  if (shouldUseGripperMode()) {
    std::lock_guard<std::mutex> lock(command_mutex_);
    if (command_state_initialized_) {
      auto it_l = latest_joint_state_map_.find(left_gripper_joint_name_);
      if (it_l != latest_joint_state_map_.end()) {
        command_target_.left_gripper = it_l->second;
      }
      auto it_r = latest_joint_state_map_.find(right_gripper_joint_name_);
      if (it_r != latest_joint_state_map_.end()) {
        command_target_.right_gripper = it_r->second;
      }
    }
  }
  updateDesiredTargetFromSliders();
  if (shouldUseHandMode()) {
    publishO6Commands();
  }
}

void JointSliderPanel::updateEndEffectorModeUi() {
  const bool gripper_mode = shouldUseGripperMode();
  if (left_group_) {
    left_group_->setTitle(gripper_mode
        ? trUi("左臂 (7关节 + 夹爪)", "Left Arm (7 Joints + Gripper)")
        : trUi("左臂 (7关节 + O6手)", "Left Arm (7 Joints + O6 Hand)"));
  }
  if (right_group_) {
    right_group_->setTitle(gripper_mode
        ? trUi("右臂 (7关节 + 夹爪)", "Right Arm (7 Joints + Gripper)")
        : trUi("右臂 (7关节 + O6手)", "Right Arm (7 Joints + O6 Hand)"));
  }
  if (left_gripper_slider_.row_widget) {
    left_gripper_slider_.row_widget->setVisible(gripper_mode);
  }
  if (right_gripper_slider_.row_widget) {
    right_gripper_slider_.row_widget->setVisible(gripper_mode);
  }
  if (gripper_step_widget_) {
    gripper_step_widget_->setVisible(gripper_mode);
  }
  if (hand_control_group_) {
    hand_control_group_->setVisible(!gripper_mode);
  }
}

std::vector<double> JointSliderPanel::collectO6Pose(
    const std::array<SliderBinding, 6> &sliders) const {
  std::vector<double> pose;
  pose.reserve(sliders.size());
  for (const auto &binding : sliders) {
    pose.push_back(binding.slider ? static_cast<double>(binding.slider->value()) : 0.0);
  }
  return pose;
}

void JointSliderPanel::setO6OpenPose() {
  suppress_o6_events_ = true;
  for (size_t i = 0; i < o6_open_pose_.size(); ++i) {
    if (left_o6_sliders_[i].slider) {
      left_o6_sliders_[i].slider->setValue(o6_open_pose_[i]);
    }
    if (right_o6_sliders_[i].slider) {
      right_o6_sliders_[i].slider->setValue(o6_open_pose_[i]);
    }
  }
  suppress_o6_events_ = false;
  publishO6Commands();
  setStatus(trUi("已发送 O6 张开指令", "Sent O6 Open command"), "#E3F2FD");
}

void JointSliderPanel::setO6ClosedPose() {
  suppress_o6_events_ = true;
  for (auto &binding : left_o6_sliders_) {
    if (binding.slider) {
      binding.slider->setValue(0);
    }
  }
  for (auto &binding : right_o6_sliders_) {
    if (binding.slider) {
      binding.slider->setValue(0);
    }
  }
  suppress_o6_events_ = false;
  publishO6Commands();
  setStatus(trUi("已发送 O6 握拳指令", "Sent O6 Close command"), "#E3F2FD");
}

void JointSliderPanel::publishO6Commands() {
  if (!shouldUseHandMode() || !left_o6_command_pub_ || !right_o6_command_pub_ || !node_) {
    return;
  }

  auto publish_pose = [this](const std::vector<double> &pose,
                             const rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr &pub) {
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = node_->get_clock()->now();
    msg.name = o6_joint_names_;
    msg.position = pose;
    msg.velocity.assign(pose.size(), 0.0);
    msg.effort.assign(pose.size(), 0.0);
    pub->publish(msg);
  };

  publish_pose(collectO6Pose(left_o6_sliders_), left_o6_command_pub_);
  publish_pose(collectO6Pose(right_o6_sliders_), right_o6_command_pub_);
}

void JointSliderPanel::applyRobotDescriptionXml(const std::string &urdf_xml,
                                                const std::string &source_name) {
  if (urdf_xml.empty()) {
    return;
  }
  setupPreviewModel(urdf_xml);
  preview_dirty_ = true;
  if (applyUrdfJointLimits(urdf_xml)) {
    joint_limits_loaded_ = true;
    joint_limits_source_node_ = source_name;
  }
  scheduleLivePreview();
}

bool JointSliderPanel::loadJointLimitsFromRobotDescription() {
  if (joint_limits_loaded_ && preview_model_ready_) {
    return true;
  }
  if (!node_ || !rclcpp::ok()) {
    return false;
  }
  const auto now = std::chrono::steady_clock::now();
  if (description_request_in_flight_ && now < description_request_deadline_) {
    return false;
  }

  std::vector<std::string> candidate_nodes = {
      "/robot_state_publisher", "/controller_manager", "/move_group"};

  // Also probe namespaced instances without blocking the Qt GUI thread.
  std::set<std::string> candidate_set(candidate_nodes.begin(), candidate_nodes.end());
  const auto graph_nodes = node_->get_node_graph_interface()->get_node_names_and_namespaces();
  for (const auto &entry : graph_nodes) {
    const std::string &name = entry.first;
    const std::string &ns = entry.second;
    if (name.find("controller_manager") == std::string::npos &&
        name.find("robot_state_publisher") == std::string::npos &&
        name.find("move_group") == std::string::npos) {
      continue;
    }

    std::string full_name = ns;
    if (full_name.empty()) {
      full_name = "/";
    }
    if (full_name.back() != '/') {
      full_name.push_back('/');
    }
    full_name += name;
    candidate_set.insert(full_name);
  }
  candidate_nodes.assign(candidate_set.begin(), candidate_set.end());

  struct BatchTracker {
    int remaining{0};
    bool applied{false};
  };
  auto tracker = std::make_shared<BatchTracker>();
  QPointer<JointSliderPanel> guard(this);
  int dispatched = 0;

  for (const auto &node_name : candidate_nodes) {
    auto &param_client = async_param_clients_[node_name];
    if (!param_client) {
      param_client = std::make_shared<rclcpp::AsyncParametersClient>(node_, node_name);
    }
    if (!param_client->service_is_ready()) {
      continue;
    }
    ++tracker->remaining;
    ++dispatched;
    param_client->get_parameters(
        {"robot_description"},
        [guard, tracker, node_name](std::shared_future<std::vector<rclcpp::Parameter>> future) {
          std::string urdf_xml;
          try {
            const auto params = future.get();
            if (!params.empty() &&
                params[0].get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
              urdf_xml = params[0].as_string();
            }
          } catch (const std::exception &) {
            urdf_xml.clear();
          }
          if (!guard) {
            return;
          }
          QMetaObject::invokeMethod(
              guard,
              [guard, tracker, urdf_xml = std::move(urdf_xml), node_name]() {
                if (!guard) {
                  return;
                }
                if (!tracker->applied && !urdf_xml.empty()) {
                  tracker->applied = true;
                  guard->applyRobotDescriptionXml(urdf_xml, node_name);
                }
                if (--tracker->remaining <= 0) {
                  guard->description_request_in_flight_ = false;
                }
              },
              Qt::QueuedConnection);
        });
  }

  if (dispatched > 0) {
    description_request_in_flight_ = true;
    description_request_deadline_ = now + 2s;
  }
  return joint_limits_loaded_;
}

void JointSliderPanel::onInitialize() {
  node_ = std::make_shared<rclcpp::Node>("openarmx_joint_slider_panel");

  left_forward_pub_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>(
      "left_forward_position_controller/commands", 10);
  right_forward_pub_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>(
      "right_forward_position_controller/commands", 10);
  left_o6_command_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(
      "openarmx/o6/left/command", 10);
  right_o6_command_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(
      "openarmx/o6/right/command", 10);

  joint_state_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", 30,
      std::bind(&JointSliderPanel::jointStateCallback, this, std::placeholders::_1));

  // Primary fast non-blocking source via transient_local /robot_description topic.
  rclcpp::QoS description_qos(rclcpp::KeepLast(1));
  description_qos.reliable();
  description_qos.transient_local();
  QPointer<JointSliderPanel> guard(this);
  robot_description_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "/robot_description", description_qos,
      [guard](const std_msgs::msg::String::SharedPtr msg) {
        if (!guard || !msg || msg->data.empty()) {
          return;
        }
        guard->applyRobotDescriptionXml(msg->data, "/robot_description(topic)");
      });

  const std::array<std::string, 2> safety_topics = {
      "openarmx_left_hardware_params/safety_alert",
      "openarmx_right_hardware_params/safety_alert",
  };
  for (size_t arm = 0; arm < 2; ++arm) {
    safety_alert_subs_[arm] = node_->create_subscription<std_msgs::msg::String>(
        safety_topics[arm], description_qos,
        [guard, arm](const std_msgs::msg::String::SharedPtr msg) {
          if (!guard || !msg) {
            return;
          }
          guard->safetyAlertCallback(arm, msg);
        });
  }

  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);

  ros_spin_timer_ = new QTimer(this);
  connect(ros_spin_timer_, &QTimer::timeout, this, [this]() {
    if (executor_ && rclcpp::ok()) {
      executor_->spin_some();
    }
  });
  ros_spin_timer_->start(50);

  status_timer_ = new QTimer(this);
  connect(status_timer_, &QTimer::timeout, this, &JointSliderPanel::updateStatusText);
  status_timer_->start(1000);

  preview_tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(node_);
  preview_send_timer_ = new QTimer(this);
  preview_send_timer_->setSingleShot(true);
  connect(preview_send_timer_, &QTimer::timeout, this, &JointSliderPanel::onPreviewClicked);

  preview_publish_timer_ = new QTimer(this);
  connect(preview_publish_timer_, &QTimer::timeout, this, &JointSliderPanel::onPreviewPublishTimer);
  preview_publish_timer_->start(50);

  live_preview_enabled_ = true;
  last_preview_send_time_ = std::chrono::steady_clock::now();
  preview_hold_until_time_ = std::chrono::steady_clock::time_point::min();
  preview_model_retry_time_ = std::chrono::steady_clock::now();

  applyDefaultSliderRanges();
  if (!loadJointLimitsFromRobotDescription()) {
    joint_limits_loaded_ = false;
    joint_limits_source_node_.clear();
  }

  updateDesiredTargetFromSliders();
  startCommandWorker();
  updateStatusText();
}

bool JointSliderPanel::anyHardwarePaused() const {
  return hw_paused_[0] || hw_paused_[1];
}

void JointSliderPanel::safetyAlertCallback(size_t arm, const std_msgs::msg::String::SharedPtr msg) {
  if (arm >= 2 || !msg) {
    return;
  }
  const std::string &data = msg->data;
  const bool paused =
      data.rfind("MOTION_PAUSED", 0) == 0 ||
      data.rfind("FAULT_LATCHED", 0) == 0 ||
      data.rfind("MOTOR_HEALTH_FAULT", 0) == 0 ||
      data.find("rearm=IN_PROGRESS") != std::string::npos;
  const bool ok = !paused && (data.rfind("OK", 0) == 0);

  if (paused) {
    const bool has_live = hasArmJointStates(arm);
    const TargetState live = has_live ? targetStateFromLatestJointStates() : TargetState{};
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      hw_paused_[arm] = true;
      resync_after_pause_[arm] = true;
      // Immediately cancel any in-flight interpolation on this arm.
      if (has_live) {
        if (arm == 0) {
          command_target_.left_arm = live.left_arm;
          desired_target_.left_arm = live.left_arm;
          command_target_.left_gripper = live.left_gripper;
          desired_target_.left_gripper = live.left_gripper;
        } else {
          command_target_.right_arm = live.right_arm;
          desired_target_.right_arm = live.right_arm;
          command_target_.right_gripper = live.right_gripper;
          desired_target_.right_gripper = live.right_gripper;
        }
      } else {
        if (arm == 0) {
          desired_target_.left_arm = command_target_.left_arm;
          desired_target_.left_gripper = command_target_.left_gripper;
        } else {
          desired_target_.right_arm = command_target_.right_arm;
          desired_target_.right_gripper = command_target_.right_gripper;
        }
      }
    }
    if (has_live) {
      applyArmJointStateToSliders(arm);
    }
    command_cv_.notify_all();
    updateStatusText();
    return;
  }

  if (ok) {
    bool was_paused = false;
    const bool has_live = hasArmJointStates(arm);
    const TargetState live = has_live ? targetStateFromLatestJointStates() : TargetState{};
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      was_paused = hw_paused_[arm];
      hw_paused_[arm] = false;
      if (was_paused || resync_after_pause_[arm]) {
        if (has_live) {
          if (arm == 0) {
            command_target_.left_arm = live.left_arm;
            desired_target_.left_arm = live.left_arm;
            command_target_.left_gripper = live.left_gripper;
            desired_target_.left_gripper = live.left_gripper;
          } else {
            command_target_.right_arm = live.right_arm;
            desired_target_.right_arm = live.right_arm;
            command_target_.right_gripper = live.right_gripper;
            desired_target_.right_gripper = live.right_gripper;
          }
          arm_state_initialized_[arm] = true;
          command_state_initialized_ = arm_state_initialized_[0] || arm_state_initialized_[1];
          resync_after_pause_[arm] = false;
        } else {
          resync_after_pause_[arm] = true;
        }
      }
    }
    if ((was_paused || has_live) && has_live) {
      applyArmJointStateToSliders(arm);
    }
    command_cv_.notify_all();
    if (was_paused) {
      updateStatusText();
    }
  }
}

void JointSliderPanel::jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg) {
  // Merge incoming joint states so split-frame or single-arm /joint_states never clobber the peer arm.
  const size_t n = std::min(msg->name.size(), msg->position.size());
  for (size_t i = 0; i < n; ++i) {
    if (std::isfinite(msg->position[i])) {
      latest_joint_state_map_[msg->name[i]] = msg->position[i];
    }
  }
  has_joint_state_ = !latest_joint_state_map_.empty();

  const std::array<bool, 2> arm_ready = {hasArmJointStates(0), hasArmJointStates(1)};
  if (!arm_ready[0] && !arm_ready[1]) {
    return;
  }

  const TargetState current_state = targetStateFromLatestJointStates();
  std::array<bool, 2> should_sync_sliders = {false, false};
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    for (size_t arm = 0; arm < 2; ++arm) {
      if (!arm_ready[arm]) continue;
      const bool needs_init = !arm_state_initialized_[arm];
      const bool force_resync = hw_paused_[arm] || resync_after_pause_[arm];
      const bool idle_track =
          !slider_interacting_ && armTargetsApproxEqual(desired_target_, command_target_, arm);
      if (needs_init || force_resync || idle_track) {
        if (arm == 0) {
          command_target_.left_arm = current_state.left_arm;
          desired_target_.left_arm = current_state.left_arm;
          command_target_.left_gripper = current_state.left_gripper;
          desired_target_.left_gripper = current_state.left_gripper;
        } else {
          command_target_.right_arm = current_state.right_arm;
          desired_target_.right_arm = current_state.right_arm;
          command_target_.right_gripper = current_state.right_gripper;
          desired_target_.right_gripper = current_state.right_gripper;
        }
        arm_state_initialized_[arm] = true;
        if (!hw_paused_[arm]) {
          resync_after_pause_[arm] = false;
        }
        should_sync_sliders[arm] = true;
      }
    }
    command_state_initialized_ = arm_state_initialized_[0] || arm_state_initialized_[1];
  }

  for (size_t arm = 0; arm < 2; ++arm) {
    if (should_sync_sliders[arm]) {
      applyArmJointStateToSliders(arm);
    }
  }

  command_cv_.notify_all();

  if (!auto_sync_done_) {
    auto_sync_done_ = true;
    setStatus(trUi("已启用 /joint_states 实时同步显示", "Synced with live /joint_states"), "#E3F2FD");
  }
  scheduleLivePreview();
}

bool JointSliderPanel::hasArmJointStates(size_t arm) const {
  const auto &names = (arm == 0) ? left_arm_joint_names_ : right_arm_joint_names_;
  for (const auto &j : names) {
    if (latest_joint_state_map_.find(j) == latest_joint_state_map_.end()) {
      return false;
    }
  }
  return true;
}

bool JointSliderPanel::hasAllTargetJointStates() const {
  return hasArmJointStates(0) && hasArmJointStates(1);
}

JointSliderPanel::TargetState JointSliderPanel::targetStateFromLatestJointStates() const {
  TargetState target = collectTargetStateFromSliders();

  if (hasArmJointStates(0)) {
    for (size_t i = 0; i < left_arm_joint_names_.size(); ++i) {
      target.left_arm[i] = latest_joint_state_map_.at(left_arm_joint_names_[i]);
    }
  }
  if (hasArmJointStates(1)) {
    for (size_t i = 0; i < right_arm_joint_names_.size(); ++i) {
      target.right_arm[i] = latest_joint_state_map_.at(right_arm_joint_names_[i]);
    }
  }

  if (shouldUseGripperMode()) {
    auto it_l = latest_joint_state_map_.find(left_gripper_joint_name_);
    if (it_l != latest_joint_state_map_.end()) {
      target.left_gripper = it_l->second;
    }
    auto it_r = latest_joint_state_map_.find(right_gripper_joint_name_);
    if (it_r != latest_joint_state_map_.end()) {
      target.right_gripper = it_r->second;
    }
  }
  return target;
}

bool JointSliderPanel::applyArmJointStateToSliders(size_t arm) {
  if (!has_joint_state_ || !hasArmJointStates(arm)) {
    return false;
  }

  suppress_slider_events_ = true;
  if (arm == 0) {
    for (size_t i = 0; i < left_arm_sliders_.size(); ++i) {
      const double rad = latest_joint_state_map_.at(left_arm_joint_names_[i]);
      const int raw = static_cast<int>(std::lround(rad * kArmSliderScale));
      left_arm_sliders_[i].slider->setValue(std::clamp(
          raw, left_arm_sliders_[i].slider->minimum(), left_arm_sliders_[i].slider->maximum()));
    }
    if (shouldUseGripperMode()) {
      auto it = latest_joint_state_map_.find(left_gripper_joint_name_);
      if (it != latest_joint_state_map_.end()) {
        const int left_mm = static_cast<int>(std::lround(it->second * 1000.0));
        left_gripper_slider_.slider->setValue(std::clamp(
            left_mm, left_gripper_slider_.slider->minimum(), left_gripper_slider_.slider->maximum()));
      }
    }
  } else {
    for (size_t i = 0; i < right_arm_sliders_.size(); ++i) {
      const double rad = latest_joint_state_map_.at(right_arm_joint_names_[i]);
      const int raw = static_cast<int>(std::lround(rad * kArmSliderScale));
      right_arm_sliders_[i].slider->setValue(std::clamp(
          raw, right_arm_sliders_[i].slider->minimum(), right_arm_sliders_[i].slider->maximum()));
    }
    if (shouldUseGripperMode()) {
      auto it = latest_joint_state_map_.find(right_gripper_joint_name_);
      if (it != latest_joint_state_map_.end()) {
        const int right_mm = static_cast<int>(std::lround(it->second * 1000.0));
        right_gripper_slider_.slider->setValue(std::clamp(
            right_mm, right_gripper_slider_.slider->minimum(), right_gripper_slider_.slider->maximum()));
      }
    }
  }
  suppress_slider_events_ = false;
  return true;
}

bool JointSliderPanel::applyJointStateToSliders() {
  const bool l = applyArmJointStateToSliders(0);
  const bool r = applyArmJointStateToSliders(1);
  return l || r;
}

void JointSliderPanel::onHandsUpClicked() {
  if (!node_) {
    setStatus(trUi("面板尚未初始化", "Panel not initialized"), "#FFCDD2");
    return;
  }
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    if (anyHardwarePaused()) {
      setStatus(trUi("硬件故障暂停锁存中，已禁止发送 Hands Up 指令；请先人工恢复控制",
                     "Hardware fault paused; Hands Up blocked until manual rearm"),
                "#FFCDD2");
      return;
    }
  }

  suppress_slider_events_ = true;

  for (size_t i = 0; i < left_arm_sliders_.size(); ++i) {
    const double target = (i == 3) ? 1.8 : 0.0;
    const int raw = static_cast<int>(std::lround(target * kArmSliderScale));
    left_arm_sliders_[i].slider->setValue(std::clamp(
        raw, left_arm_sliders_[i].slider->minimum(), left_arm_sliders_[i].slider->maximum()));
  }

  for (size_t i = 0; i < right_arm_sliders_.size(); ++i) {
    const double target = (i == 3) ? 1.8 : 0.0;
    const int raw = static_cast<int>(std::lround(target * kArmSliderScale));
    right_arm_sliders_[i].slider->setValue(std::clamp(
        raw, right_arm_sliders_[i].slider->minimum(), right_arm_sliders_[i].slider->maximum()));
  }

  left_gripper_slider_.slider->setValue(
      std::clamp(0, left_gripper_slider_.slider->minimum(), left_gripper_slider_.slider->maximum()));
  right_gripper_slider_.slider->setValue(
      std::clamp(0, right_gripper_slider_.slider->minimum(), right_gripper_slider_.slider->maximum()));

  suppress_slider_events_ = false;
  updateDesiredTargetFromSliders();
  setStatus(trUi("已设置 Hands Up 目标位，正在按步长分段执行", "Hands Up target set; stepping toward target"), "#E3F2FD");
}

void JointSliderPanel::onJointStepSliderChanged(int value) {
  std::lock_guard<std::mutex> lock(command_mutex_);
  joint_step_mrad_ = std::clamp(value, 1, 200);
  if (joint_step_value_label_) {
    joint_step_value_label_->setText(QString("%1 mrad").arg(joint_step_mrad_));
  }
  command_cv_.notify_all();
}

void JointSliderPanel::onGripperStepSliderChanged(int value) {
  std::lock_guard<std::mutex> lock(command_mutex_);
  gripper_step_tenth_mm_ = std::clamp(value, 1, 100);
  if (gripper_step_value_label_) {
    gripper_step_value_label_->setText(
        QString("%1 mm").arg(static_cast<double>(gripper_step_tenth_mm_) / 10.0, 0, 'f', 1));
  }
  command_cv_.notify_all();
}

double JointSliderPanel::jointStepRad() const {
  return static_cast<double>(std::clamp(joint_step_mrad_, 1, 200)) / 1000.0;
}

double JointSliderPanel::gripperStepMeters() const {
  return static_cast<double>(std::clamp(gripper_step_tenth_mm_, 1, 100)) / 10000.0;
}

void JointSliderPanel::setHomeSliders() {
  suppress_slider_events_ = true;

  for (auto &binding : left_arm_sliders_) {
    binding.slider->setValue(std::clamp(0, binding.slider->minimum(), binding.slider->maximum()));
  }
  for (auto &binding : right_arm_sliders_) {
    binding.slider->setValue(std::clamp(0, binding.slider->minimum(), binding.slider->maximum()));
  }
  left_gripper_slider_.slider->setValue(
      std::clamp(0, left_gripper_slider_.slider->minimum(), left_gripper_slider_.slider->maximum()));
  right_gripper_slider_.slider->setValue(
      std::clamp(0, right_gripper_slider_.slider->minimum(), right_gripper_slider_.slider->maximum()));

  suppress_slider_events_ = false;
}

void JointSliderPanel::onHomeClicked() {
  if (!node_) {
    setStatus(trUi("面板尚未初始化", "Panel not initialized"), "#FFCDD2");
    return;
  }
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    if (anyHardwarePaused()) {
      setStatus(trUi("硬件故障暂停锁存中，已禁止发送 Home 指令；请先人工恢复控制",
                     "Hardware fault paused; Home blocked until manual rearm"),
                "#FFCDD2");
      return;
    }
  }

  setHomeSliders();
  updateDesiredTargetFromSliders();
  setStatus(trUi("已设置 Home 目标位，正在按步长分段执行", "Home target set; stepping toward target"), "#E3F2FD");
}

void JointSliderPanel::scheduleLivePreview() {
  preview_dirty_ = true;
  if (!live_preview_enabled_ || !preview_send_timer_) {
    return;
  }

  const auto now = std::chrono::steady_clock::now();
  if (now - last_preview_send_time_ > 40ms && !preview_send_timer_->isActive()) {
    onPreviewClicked();
    return;
  }

  preview_send_timer_->start(40);
}

void JointSliderPanel::onPreviewClicked() {
  publishPreviewTransforms();
}

bool JointSliderPanel::setupPreviewModel(const std::string &urdf_xml) {
  if (urdf_xml.empty()) {
    if (node_) {
      RCLCPP_WARN(node_->get_logger(), "setupPreviewModel skipped: empty URDF");
    }
    return false;
  }
  if (!kdl_parser::treeFromString(urdf_xml, preview_kdl_tree_)) {
    preview_model_ready_ = false;
    if (node_) {
      RCLCPP_ERROR(node_->get_logger(), "setupPreviewModel failed: kdl_parser::treeFromString failed");
    }
    return false;
  }

  const auto root_it = preview_kdl_tree_.getRootSegment();
  if (root_it == preview_kdl_tree_.getSegments().end()) {
    preview_model_ready_ = false;
    if (node_) {
      RCLCPP_ERROR(node_->get_logger(), "setupPreviewModel failed: root segment not found");
    }
    return false;
  }
  preview_root_link_ = root_it->first;
  preview_anchor_frame_ = preview_root_link_;

  preview_mimic_map_.clear();
  urdf::Model model;
  if (model.initString(urdf_xml)) {
    for (const auto &entry : model.joints_) {
      const auto &joint = entry.second;
      if (!joint || !joint->mimic) {
        continue;
      }
      preview_mimic_map_[entry.first] = {
          joint->mimic->joint_name,
          {joint->mimic->multiplier, joint->mimic->offset}};
    }
  }

  preview_model_ready_ = true;
  if (node_) {
    RCLCPP_INFO(node_->get_logger(), "setupPreviewModel ok: root=%s, segments=%u",
                preview_root_link_.c_str(), preview_kdl_tree_.getNrOfSegments());
  }
  return true;
}

void JointSliderPanel::collectPreviewTransforms(
    const KDL::SegmentMap::const_iterator &segment_it,
    const std::map<std::string, double> &joint_positions, const rclcpp::Time &stamp,
    const std::string &frame_prefix, const std::string &frame_separator,
    std::vector<geometry_msgs::msg::TransformStamped> &out) const {
  for (const auto &child_pair : segment_it->second.children) {
    const auto &child_it = child_pair;
    const std::string &child_name = child_it->first;
    const KDL::Segment &segment = child_it->second.segment;
    const KDL::Joint &joint = segment.getJoint();

    double q = 0.0;
    if (joint.getType() != KDL::Joint::None) {
      const auto pos_it = joint_positions.find(joint.getName());
      if (pos_it != joint_positions.end()) {
        q = pos_it->second;
      }
    }

    const KDL::Frame edge = segment.pose(q);
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = stamp;
    tf.header.frame_id = frame_prefix + frame_separator + segment_it->first;
    tf.child_frame_id = frame_prefix + frame_separator + child_name;
    tf.transform.translation.x = edge.p.x();
    tf.transform.translation.y = edge.p.y();
    tf.transform.translation.z = edge.p.z();
    double qx = 0.0;
    double qy = 0.0;
    double qz = 0.0;
    double qw = 1.0;
    edge.M.GetQuaternion(qx, qy, qz, qw);
    tf.transform.rotation.x = qx;
    tf.transform.rotation.y = qy;
    tf.transform.rotation.z = qz;
    tf.transform.rotation.w = qw;
    out.push_back(tf);

    collectPreviewTransforms(child_it, joint_positions, stamp, frame_prefix, frame_separator, out);
  }
}

void JointSliderPanel::publishPreviewTransforms() {
  if (!node_ || !live_preview_enabled_ || !preview_tf_broadcaster_ || !preview_model_ready_) {
    return;
  }

  const auto root_it = preview_kdl_tree_.getRootSegment();
  if (root_it == preview_kdl_tree_.getSegments().end()) {
    return;
  }

  const TargetState preview_target = collectTargetStateFromSliders();
  std::map<std::string, double> joint_positions;

  for (size_t i = 0; i < left_arm_joint_names_.size() && i < preview_target.left_arm.size(); ++i) {
    joint_positions[left_arm_joint_names_[i]] = preview_target.left_arm[i];
  }
  for (size_t i = 0; i < right_arm_joint_names_.size() && i < preview_target.right_arm.size(); ++i) {
    joint_positions[right_arm_joint_names_[i]] = preview_target.right_arm[i];
  }
  joint_positions[left_gripper_joint_name_] = preview_target.left_gripper;
  joint_positions[right_gripper_joint_name_] = preview_target.right_gripper;

  for (const auto &entry : preview_mimic_map_) {
    const auto source_it = joint_positions.find(entry.second.first);
    if (source_it == joint_positions.end()) {
      continue;
    }
    const double multiplier = entry.second.second.first;
    const double offset = entry.second.second.second;
    joint_positions[entry.first] = source_it->second * multiplier + offset;
  }

  const rclcpp::Time stamp = node_->get_clock()->now();
  std::vector<geometry_msgs::msg::TransformStamped> transforms;
  transforms.reserve((preview_kdl_tree_.getNrOfSegments() + 1) * 2);

  auto append_preview_set = [&](const std::string &prefix, const std::string &separator) {
    geometry_msgs::msg::TransformStamped anchor_tf;
    anchor_tf.header.stamp = stamp;
    anchor_tf.header.frame_id = "world";
    anchor_tf.child_frame_id = prefix + separator + preview_root_link_;
    anchor_tf.transform.translation.x = 0.0;
    anchor_tf.transform.translation.y = 0.0;
    anchor_tf.transform.translation.z = 0.0;
    anchor_tf.transform.rotation.x = 0.0;
    anchor_tf.transform.rotation.y = 0.0;
    anchor_tf.transform.rotation.z = 0.0;
    anchor_tf.transform.rotation.w = 1.0;
    transforms.push_back(anchor_tf);

    collectPreviewTransforms(root_it, joint_positions, stamp, prefix, separator, transforms);
  };

  // Publish both naming styles to match different TF Prefix concatenation behaviors in RViz.
  append_preview_set("preview", "_");   // preview_world
  append_preview_set("preview_", "/");  // preview_/world

  if (!transforms.empty()) {
    preview_tf_broadcaster_->sendTransform(transforms);
    last_preview_send_time_ = std::chrono::steady_clock::now();
    last_published_preview_target_ = preview_target;
    has_published_preview_ = true;
    preview_dirty_ = false;
  }
}

void JointSliderPanel::startPreviewHold(std::chrono::milliseconds duration) {
  preview_hold_until_time_ = std::chrono::steady_clock::now() + duration;
}

void JointSliderPanel::stopPreviewHold() {
  preview_hold_until_time_ = std::chrono::steady_clock::time_point::min();
}

void JointSliderPanel::onPreviewPublishTimer() {
  if (!live_preview_enabled_) {
    return;
  }

  const auto now = std::chrono::steady_clock::now();
  if (preview_model_ready_) {
    const TargetState current_target = collectTargetStateFromSliders();
    const bool changed = preview_dirty_ || !has_published_preview_ ||
                         !targetStatesApproxEqual(current_target, last_published_preview_target_);
    const bool keepalive_due = (now - last_preview_send_time_) >= 500ms;  // 2 Hz keepalive
    if (changed || keepalive_due) {
      publishPreviewTransforms();
    }
    return;
  }

  if (now < preview_model_retry_time_) {
    return;
  }
  preview_model_retry_time_ = now + 2s;
  loadJointLimitsFromRobotDescription();
}

JointSliderPanel::TargetState JointSliderPanel::collectTargetStateFromSliders() const {
  TargetState target;
  target.left_arm.reserve(7);
  target.right_arm.reserve(7);

  for (const auto &binding : left_arm_sliders_) {
    target.left_arm.push_back(static_cast<double>(binding.slider->value()) / kArmSliderScale);
  }
  for (const auto &binding : right_arm_sliders_) {
    target.right_arm.push_back(static_cast<double>(binding.slider->value()) / kArmSliderScale);
  }

  target.left_gripper = static_cast<double>(left_gripper_slider_.slider->value()) / 1000.0;
  target.right_gripper = static_cast<double>(right_gripper_slider_.slider->value()) / 1000.0;

  return target;
}

void JointSliderPanel::updateDesiredTargetFromSliders() {
  const TargetState target = collectTargetStateFromSliders();
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    // Only update desired target on non-paused arms; paused arms stay locked at current command_target_.
    if (!hw_paused_[0] && !resync_after_pause_[0]) {
      desired_target_.left_arm = target.left_arm;
      desired_target_.left_gripper = target.left_gripper;
    }
    if (!hw_paused_[1] && !resync_after_pause_[1]) {
      desired_target_.right_arm = target.right_arm;
      desired_target_.right_gripper = target.right_gripper;
    }
  }
  command_cv_.notify_all();
  scheduleLivePreview();
}

void JointSliderPanel::startCommandWorker() {
  std::lock_guard<std::mutex> lock(command_mutex_);
  if (command_worker_running_) {
    return;
  }
  command_worker_running_ = true;
  command_state_initialized_ = false;
  arm_state_initialized_ = {false, false};
  command_worker_ = std::thread(&JointSliderPanel::commandWorkerLoop, this);
}

void JointSliderPanel::stopCommandWorker() {
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    if (!command_worker_running_) {
      return;
    }
    command_worker_running_ = false;
  }
  command_cv_.notify_all();
  if (command_worker_.joinable()) {
    command_worker_.join();
  }
}

bool JointSliderPanel::stepTowardsTarget(TargetState &current, const TargetState &target,
                                         double arm_step_rad, double gripper_step_m,
                                         bool step_left, bool step_right,
                                         bool &left_moved_out, bool &right_moved_out) const {
  auto step_scalar = [](double &value, double target_value, double step) {
    const double delta = target_value - value;
    if (std::abs(delta) <= step) {
      value = target_value;
      return std::abs(delta) > 1e-9;
    }
    value += (delta > 0.0 ? step : -step);
    return true;
  };

  left_moved_out = false;
  right_moved_out = false;
  if (step_left) {
    for (size_t i = 0; i < current.left_arm.size() && i < target.left_arm.size(); ++i) {
      left_moved_out = step_scalar(current.left_arm[i], target.left_arm[i], arm_step_rad) || left_moved_out;
    }
    if (shouldUseGripperMode()) {
      left_moved_out = step_scalar(current.left_gripper, target.left_gripper, gripper_step_m) || left_moved_out;
    }
  }
  if (step_right) {
    for (size_t i = 0; i < current.right_arm.size() && i < target.right_arm.size(); ++i) {
      right_moved_out = step_scalar(current.right_arm[i], target.right_arm[i], arm_step_rad) || right_moved_out;
    }
    if (shouldUseGripperMode()) {
      right_moved_out = step_scalar(current.right_gripper, target.right_gripper, gripper_step_m) || right_moved_out;
    }
  }
  return left_moved_out || right_moved_out;
}

bool JointSliderPanel::armTargetsApproxEqual(const TargetState &lhs, const TargetState &rhs, size_t arm) const {
  constexpr double kArmEpsilon = 1e-6;
  constexpr double kGripperEpsilon = 1e-6;
  const auto &la = (arm == 0) ? lhs.left_arm : lhs.right_arm;
  const auto &ra = (arm == 0) ? rhs.left_arm : rhs.right_arm;
  if (la.size() != ra.size()) {
    return false;
  }
  for (size_t i = 0; i < la.size(); ++i) {
    if (std::abs(la[i] - ra[i]) > kArmEpsilon) {
      return false;
    }
  }
  if (shouldUseGripperMode()) {
    const double lg = (arm == 0) ? lhs.left_gripper : lhs.right_gripper;
    const double rg = (arm == 0) ? rhs.left_gripper : rhs.right_gripper;
    if (std::abs(lg - rg) > kGripperEpsilon) {
      return false;
    }
  }
  return true;
}

bool JointSliderPanel::targetStatesApproxEqual(const TargetState &lhs, const TargetState &rhs) const {
  return armTargetsApproxEqual(lhs, rhs, 0) && armTargetsApproxEqual(lhs, rhs, 1);
}

void JointSliderPanel::commandWorkerLoop() {
  using clock = std::chrono::steady_clock;
  auto next_tick = clock::now();

  while (true) {
    TargetState desired;
    TargetState command;
    double arm_step = 0.02;
    double gripper_step = 0.001;
    bool step_left = false;
    bool step_right = false;
    bool running = false;

    {
      std::unique_lock<std::mutex> lock(command_mutex_);
      command_cv_.wait_until(lock, next_tick);
      running = command_worker_running_;
      if (!running) {
        break;
      }

      desired = desired_target_;
      command = command_target_;
      arm_step = jointStepRad();
      gripper_step = gripperStepMeters();
      step_left = arm_state_initialized_[0] && !hw_paused_[0] && !resync_after_pause_[0];
      step_right = arm_state_initialized_[1] && !hw_paused_[1] && !resync_after_pause_[1];
    }

    bool left_moved = false;
    bool right_moved = false;
    if (step_left || step_right) {
      stepTowardsTarget(command, desired, arm_step, gripper_step, step_left, step_right,
                        left_moved, right_moved);
    }

    if (left_moved || right_moved) {
      bool send_left = left_moved;
      bool send_right = right_moved;
      {
        std::lock_guard<std::mutex> lock(command_mutex_);
        // Re-check pause state before publishing so pause cancels interpolation immediately.
        if (hw_paused_[0] || resync_after_pause_[0]) send_left = false;
        if (hw_paused_[1] || resync_after_pause_[1]) send_right = false;
        if (send_left) {
          command_target_.left_arm = command.left_arm;
          command_target_.left_gripper = command.left_gripper;
        }
        if (send_right) {
          command_target_.right_arm = command.right_arm;
          command_target_.right_gripper = command.right_gripper;
        }
      }
      if (send_left || send_right) {
        sendWithForwardControllers(command, send_left, send_right);
      }
    }

    next_tick = clock::now() + 20ms;
  }
}

std::vector<double> JointSliderPanel::buildForwardCommand(const std::vector<double> &arm_joints,
                                                          double gripper) const {
  std::vector<double> cmd = arm_joints;
  if (shouldUseGripperMode()) {
    cmd.push_back(gripper);
  }
  return cmd;
}

bool JointSliderPanel::sendWithForwardControllers(const TargetState &target,
                                                  bool send_left, bool send_right) {
  bool published = false;
  if (send_left && left_forward_pub_ && target.left_arm.size() == 7) {
    std_msgs::msg::Float64MultiArray left_msg;
    left_msg.data = buildForwardCommand(target.left_arm, target.left_gripper);
    left_forward_pub_->publish(left_msg);
    published = true;
  }
  if (send_right && right_forward_pub_ && target.right_arm.size() == 7) {
    std_msgs::msg::Float64MultiArray right_msg;
    right_msg.data = buildForwardCommand(target.right_arm, target.right_gripper);
    right_forward_pub_->publish(right_msg);
    published = true;
  }
  return published;
}

void JointSliderPanel::setStatus(const QString &text, const QString &color_hex) {
  if (!status_label_) {
    return;
  }
  if (status_label_->text() != text) {
    status_label_->setText(text);
  }
  const QString css =
      QString("background-color: %1; padding: 6px; border-radius: 4px;").arg(color_hex);
  if (status_label_->styleSheet() != css) {
    status_label_->setStyleSheet(css);
  }
}

void JointSliderPanel::updateStatusText() {
  if (!node_) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    if (anyHardwarePaused()) {
      setStatus(
          trUi("硬件故障暂停锁存中：已停止滑块插值并禁止发送控制指令；人工恢复控制后自动按实测位重同步",
               "Hardware fault paused: interpolation stopped & commands blocked; will resync to measured state after manual rearm"),
          "#FFCDD2");
      return;
    }
  }

  const QString joint_state_str = has_joint_state_
      ? trUi("joint_states: 正常", "joint_states: OK")
      : trUi("joint_states: 等待中", "joint_states: Waiting");
  const QString limits_str =
      joint_limits_loaded_
          ? trUi("限位: 来自 %1 的 URDF", "Limits: URDF from %1")
                .arg(QString::fromStdString(joint_limits_source_node_))
          : trUi("限位: 使用默认兜底值", "Limits: default fallback");
  const QString step_str =
      shouldUseGripperMode()
          ? trUi("步长: %1 mrad / 夹爪 %2 mm", "Step: %1 mrad / Gripper %2 mm")
                .arg(joint_step_mrad_)
                .arg(static_cast<double>(gripper_step_tenth_mm_) / 10.0, 0, 'f', 1)
          : trUi("步长: %1 mrad / O6手直接发布", "Step: %1 mrad / O6 direct")
                .arg(joint_step_mrad_);
  const QString mode_str = shouldUseGripperMode()
      ? trUi("夹爪模式(8轴)", "Gripper (8-DOF)")
      : trUi("手部模式(7轴+O6)", "Hand (7-DOF+O6)");
  setStatus(trUi(
                "控制: %1 滑块直控(分段执行) | %2 | %3 | %4 | 预览: 半透明实时(按滑块目标, 不受步长影响)",
                "Control: %1 stepped sliders | %2 | %3 | %4 | Preview: live ghost")
                .arg(mode_str)
                .arg(joint_state_str, limits_str, step_str),
            "#F0F0F0");
}

void JointSliderPanel::load(const rviz_common::Config &config) {
  rviz_common::Panel::load(config);

  int mode_value = static_cast<int>(EndEffectorMode::Gripper);
  if (config.mapGetInt("end_effector_mode", &mode_value) && end_effector_mode_combo_) {
    const int index = end_effector_mode_combo_->findData(mode_value);
    if (index >= 0) {
      end_effector_mode_combo_->setCurrentIndex(index);
    }
  }

  int joint_step_mrad = joint_step_mrad_;
  if (config.mapGetInt("joint_step_mrad", &joint_step_mrad)) {
    joint_step_mrad_ = std::clamp(joint_step_mrad, 1, 200);
    if (joint_step_slider_) {
      joint_step_slider_->setValue(joint_step_mrad_);
    }
    if (joint_step_value_label_) {
      joint_step_value_label_->setText(QString("%1 mrad").arg(joint_step_mrad_));
    }
  }

  int gripper_step_tenth_mm = gripper_step_tenth_mm_;
  if (config.mapGetInt("gripper_step_tenth_mm", &gripper_step_tenth_mm)) {
    gripper_step_tenth_mm_ = std::clamp(gripper_step_tenth_mm, 1, 100);
    if (gripper_step_slider_) {
      gripper_step_slider_->setValue(gripper_step_tenth_mm_);
    }
    if (gripper_step_value_label_) {
      gripper_step_value_label_->setText(
          QString("%1 mm").arg(static_cast<double>(gripper_step_tenth_mm_) / 10.0, 0, 'f', 1));
    }
  }

  live_preview_enabled_ = true;
  QString lang;
  if (config.mapGetString("language", &lang)) {
    english_ = (lang.compare("en", Qt::CaseInsensitive) == 0);
    if (lang_button_) {
      QSignalBlocker blocker(lang_button_);
      lang_button_->setChecked(english_);
    }
    applyLanguage();
  } else {
    updateEndEffectorModeUi();
  }
}

void JointSliderPanel::save(rviz_common::Config config) const {
  rviz_common::Panel::save(config);
  config.mapSetValue("end_effector_mode", static_cast<int>(end_effector_mode_.load()));
  config.mapSetValue("joint_step_mrad", joint_step_mrad_);
  config.mapSetValue("gripper_step_tenth_mm", gripper_step_tenth_mm_);
  config.mapSetValue("language", english_ ? "en" : "zh");
}

}  // namespace openarmx_joint_slider_panel

PLUGINLIB_EXPORT_CLASS(openarmx_joint_slider_panel::JointSliderPanel, rviz_common::Panel)
