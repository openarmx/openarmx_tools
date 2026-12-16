#include "openarmx_cartesian_trajectory_panel/cartesian_trajectory_panel.hpp"

#include <pluginlib/class_list_macros.hpp>

#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QFile>
#include <QFileDialog>
#include <QFormLayout>
#include <QFrame>
#include <QGridLayout>
#include <QHeaderView>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QMessageBox>
#include <QPointer>
#include <QSaveFile>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QStandardPaths>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <set>
#include <utility>

#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace openarmx_cartesian_trajectory_panel
{
namespace
{
constexpr double kDefaultLinearSpeedMmS = 50.0;
constexpr double kDefaultAngularSpeedDegS = 10.0;
constexpr double kDefaultSpeedScale = 1.0;
constexpr double kMinLinearSpeedMmS = 1.0;
constexpr double kMaxLinearSpeedMmS = 500.0;
constexpr double kMinAngularSpeedDegS = 0.1;
constexpr double kMaxAngularSpeedDegS = 180.0;
constexpr double kMinSpeedScale = 0.1;
constexpr double kMaxSpeedScale = 5.0;
constexpr double kCommandMaxLinearSpeedMmS = 100.0;
constexpr double kCommandMaxAngularSpeedDegS = 0.5 * 180.0 / M_PI;
constexpr double kPeakSpeedRatio = 1.5;
constexpr double kMinSegmentDuration = 0.01;

constexpr int kColName = 0;
constexpr int kColX = 1;
constexpr int kColY = 2;
constexpr int kColZ = 3;
constexpr int kColRoll = 4;
constexpr int kColPitch = 5;
constexpr int kColYaw = 6;
constexpr int kColLinearSpeed = 7;
constexpr int kColAngularSpeed = 8;
constexpr int kColDuration = 9;
constexpr int kDualLeftOffset = 1;
constexpr int kDualRightOffset = 9;
constexpr int kDualDuration = 17;
constexpr int kDualColumnCount = 18;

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

double pose_distance_mm(
  const geometry_msgs::msg::Pose & from, const geometry_msgs::msg::Pose & to)
{
  const double dx = (to.position.x - from.position.x) * 1000.0;
  const double dy = (to.position.y - from.position.y) * 1000.0;
  const double dz = (to.position.z - from.position.z) * 1000.0;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

double pose_angle_deg(
  const geometry_msgs::msg::Pose & from, const geometry_msgs::msg::Pose & to)
{
  tf2::Quaternion q_from;
  tf2::Quaternion q_to;
  tf2::fromMsg(from.orientation, q_from);
  tf2::fromMsg(to.orientation, q_to);
  q_from.normalize();
  q_to.normalize();
  return q_from.angleShortestPath(q_to) * 180.0 / M_PI;
}

bool json_number(const QJsonValue & value, double & output)
{
  if (!value.isDouble()) {
    return false;
  }
  output = value.toDouble();
  return std::isfinite(output);
}

QJsonObject pose_point_json(
  const QString & name, const geometry_msgs::msg::Pose & pose,
  double linear_speed_mm_s, double angular_speed_deg_s, bool enabled = true)
{
  return QJsonObject{
    {"name", name},
    {"enabled", enabled},
    {"position_m", QJsonArray{pose.position.x, pose.position.y, pose.position.z}},
    {"orientation_quaternion_xyzw", QJsonArray{
      pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w}},
    {"linear_speed_mm_s", linear_speed_mm_s},
    {"angular_speed_deg_s", angular_speed_deg_s}};
}
}  // namespace

CartesianTrajectoryPanel::CartesianTrajectoryPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  createLayout();
  loadPersistentData();
  if (trajectories_.empty()) {
    Trajectory trajectory;
    trajectory.name = "trajectory_1";
    trajectory.mode = "left";
    trajectory.arm = "left";
    trajectory.base_frame = "openarmx_body_link0";
    trajectory.tool_frame = "openarmx_left_link7_pico";
    trajectory.left_base_frame = trajectory.base_frame;
    trajectory.left_tool_frame = trajectory.tool_frame;
    trajectory.right_base_frame = trajectory.base_frame;
    trajectory.right_tool_frame = "openarmx_right_link7_pico";
    trajectories_.push_back(std::move(trajectory));
  }
  updateTrajectoryList();
  updateSpeedSummary();
}

CartesianTrajectoryPanel::~CartesianTrajectoryPanel()
{
  if (ros_timer_) {
    ros_timer_->stop();
  }
  if (plan_timeout_timer_) {
    plan_timeout_timer_->stop();
  }
  tf_listener_.reset();
  tf_buffer_.reset();
  if (executor_ && node_ && rclcpp::ok()) {
    executor_->remove_node(node_);
  }
  executor_.reset();
  left_action_client_.reset();
  right_action_client_.reset();
  action_client_.reset();
  left_joint_action_client_.reset();
  right_joint_action_client_.reset();
  joint_action_client_.reset();
  cartesian_path_client_.reset();
  node_.reset();
}

void CartesianTrajectoryPanel::onInitialize()
{
  node_ = std::make_shared<rclcpp::Node>("openarmx_cartesian_trajectory_panel");
  cartesian_path_client_ = node_->create_client<CartesianPath>("compute_cartesian_path");
  display_trajectory_publisher_ = node_->create_publisher<moveit_msgs::msg::DisplayTrajectory>(
    "display_planned_path", rclcpp::QoS(1).transient_local());
  joint_state_subscriber_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    "joint_states", rclcpp::QoS(10), [this](sensor_msgs::msg::JointState::ConstSharedPtr message) {
      latest_joint_state_ = *message;
      latest_joint_state_time_ = std::chrono::steady_clock::now();
    });
  left_action_client_ = rclcpp_action::create_client<Action>(
    node_, "left_joint_trajectory_controller/follow_cartesian_trajectory");
  right_action_client_ = rclcpp_action::create_client<Action>(
    node_, "right_joint_trajectory_controller/follow_cartesian_trajectory");
  left_joint_action_client_ = rclcpp_action::create_client<JointAction>(
    node_, "left_joint_trajectory_controller/follow_joint_trajectory");
  right_joint_action_client_ = rclcpp_action::create_client<JointAction>(
    node_, "right_joint_trajectory_controller/follow_joint_trajectory");
  action_client_ = left_action_client_;
  joint_action_client_ = left_joint_action_client_;

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, node_, true);

  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);

  ros_timer_ = new QTimer(this);
  connect(ros_timer_, &QTimer::timeout, this, &CartesianTrajectoryPanel::spinRos);
  ros_timer_->start(30);

  plan_timeout_timer_ = new QTimer(this);
  plan_timeout_timer_->setSingleShot(true);
  plan_timeout_timer_->setInterval(10000);
  connect(plan_timeout_timer_, &QTimer::timeout, this, [this]() {
    if (!planning_in_flight_) {
      return;
    }
    ++plan_generation_;
    planning_in_flight_ = false;
    if (cartesian_path_client_) {
      cartesian_path_client_->prune_pending_requests();
    }
    updatePlanButtonState();
    setStatusBilingual(
      "仿真规划超时（10s）：/compute_cartesian_path 服务未响应",
      "Simulation planning timed out (10s): /compute_cartesian_path did not respond", true);
  });

  armChanged(arm_selector_->currentIndex());
  modeChanged(arm_selector_->currentIndex());
  setStatusBilingual("就绪：可记录当前工具 TF 点", "Ready: record current tool TF pose");
  refreshTimingDisplay();
}

void CartesianTrajectoryPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  QString value;
  if (config.mapGetString("mode", &value)) {
    const int mode_index = arm_selector_->findData(value);
    if (mode_index >= 0) {
      arm_selector_->setCurrentIndex(mode_index);
    }
  }
  if (arm_selector_->currentData().toString() != "dual" && config.mapGetString("arm", &value)) {
    arm_selector_->setCurrentIndex(value == "right" ? 1 : 0);
  }
  if (config.mapGetString("base_frame", &value)) {
    base_frame_selector_->setCurrentText(value);
  }
  if (config.mapGetString("left_base_frame", &value)) {
    base_frame_selector_->setCurrentText(value);
  }
  if (config.mapGetString("right_base_frame", &value)) {
    right_base_frame_selector_->setCurrentText(value);
  }
  QString left_tool;
  QString right_tool;
  config.mapGetString("left_tool_frame", &left_tool);
  config.mapGetString("right_tool_frame", &right_tool);
  if (left_tool.isEmpty() && right_tool.isEmpty() && config.mapGetString("tool_frame", &value)) {
    if (arm_selector_->currentIndex() == 0) {
      left_tool = value;
    } else {
      right_tool = value;
    }
  }
  tool_frame_selector_->setProperty("left_saved_frame", left_tool);
  tool_frame_selector_->setProperty("right_saved_frame", right_tool);
  const QString saved_tool = arm_selector_->currentIndex() == 0 ? left_tool : right_tool;
  if (!saved_tool.isEmpty()) {
    tool_frame_selector_->setCurrentText(saved_tool);
  }
  if (base_frame_selector_->currentIndex() < 0) {
    base_frame_selector_->setCurrentIndex(0);
  }
  if (tool_frame_selector_->currentIndex() < 0) {
    tool_frame_selector_->setCurrentIndex(0);
  }
  if (config.mapGetString("trajectory", &value)) {
    const auto matches = trajectory_list_->findItems(value, Qt::MatchExactly);
    if (!matches.empty()) {
      trajectory_list_->setCurrentItem(matches.front());
    }
  }
  if (config.mapGetString("language", &value)) {
    english_ = (value == "en");
    if (lang_button_) {
      QSignalBlocker blocker(lang_button_);
      lang_button_->setChecked(english_);
    }
    applyLanguage();
  }
}

void CartesianTrajectoryPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue("mode", arm_selector_->currentData().toString());
  config.mapSetValue("arm", selectedArm());
  config.mapSetValue("base_frame", base_frame_selector_->currentText());
  config.mapSetValue("left_base_frame", base_frame_selector_->currentText());
  config.mapSetValue("right_base_frame", right_base_frame_selector_->currentText());
  const QString current_tool = tool_frame_selector_->currentText();
  const QString left_tool = arm_selector_->currentIndex() == 0 ? current_tool :
    tool_frame_selector_->property("left_saved_frame").toString();
  const QString right_tool = arm_selector_->currentIndex() == 1 ? current_tool :
    tool_frame_selector_->property("right_saved_frame").toString();
  config.mapSetValue("left_tool_frame", left_tool);
  config.mapSetValue("right_tool_frame", right_tool);
  config.mapSetValue("tool_frame", current_tool);
  if (trajectory_list_->currentItem()) {
    config.mapSetValue("trajectory", trajectory_list_->currentItem()->text());
  }
  config.mapSetValue("language", english_ ? "en" : "zh");
}

void CartesianTrajectoryPanel::createLayout()
{
  setStyleSheet(QString::fromUtf8(kPanelButtonQss));

  auto * root = new QVBoxLayout;
  root->setContentsMargins(6, 6, 6, 6);
  root->setSpacing(6);

  auto * title_row = new QHBoxLayout;
  title_label_ = new QLabel;
  title_label_->setStyleSheet("font-weight: bold;");
  title_row->addWidget(title_label_);
  title_row->addStretch(1);
  lang_button_ = new QToolButton;
  lang_button_->setObjectName("lang_toggle_button");
  lang_button_->setText("CN/EN");
  lang_button_->setCheckable(true);
  lang_button_->setFixedHeight(24);
  lang_button_->setMinimumWidth(48);
  lang_button_->setCursor(Qt::PointingHandCursor);
  lang_button_->setStyleSheet(QString::fromUtf8(kLangButtonQss));
  connect(lang_button_, &QToolButton::toggled, this, [this](bool checked) {
    if (english_ != checked) {
      english_ = checked;
      applyLanguage();
      Q_EMIT configChanged();
    }
  });
  title_row->addWidget(lang_button_);
  settings_button_ = new QToolButton;
  settings_button_->setObjectName("trajectory_settings");
  settings_button_->setText(QString::fromUtf8("⚙"));
  connect(settings_button_, &QToolButton::clicked, this, &CartesianTrajectoryPanel::openSettings);
  title_row->addWidget(settings_button_);
  root->addLayout(title_row);

  auto * frame = new QFormLayout;
  frame_form_layout_ = frame;
  arm_selector_ = new QComboBox;
  arm_selector_->setObjectName("trajectory_mode_selector");
  arm_selector_->addItem("左臂", "left");
  arm_selector_->addItem("右臂", "right");
  arm_selector_->addItem("双臂同步", "dual");
  mode_selector_ = arm_selector_;
  connect(arm_selector_, qOverload<int>(&QComboBox::currentIndexChanged),
    this, &CartesianTrajectoryPanel::armChanged);
  connect(arm_selector_, qOverload<int>(&QComboBox::currentIndexChanged),
    this, &CartesianTrajectoryPanel::modeChanged);

  auto configure_frame_combo = [](QComboBox * combo) {
    combo->setEditable(false);
    combo->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    combo->setMinimumContentsLength(10);
  };
  base_frame_selector_ = new QComboBox;
  configure_frame_combo(base_frame_selector_);
  base_frame_selector_->addItems({"openarmx_body_link0", "world"});
  base_frame_selector_->setObjectName("base_frame_selector");
  tool_frame_selector_ = new QComboBox;
  configure_frame_combo(tool_frame_selector_);
  tool_frame_selector_->addItem("openarmx_left_link7_pico");
  tool_frame_selector_->setObjectName("tool_frame_selector");
  right_base_frame_selector_ = new QComboBox;
  configure_frame_combo(right_base_frame_selector_);
  right_base_frame_selector_->addItems({"openarmx_body_link0", "world"});
  right_tool_frame_selector_ = new QComboBox;
  configure_frame_combo(right_tool_frame_selector_);
  right_tool_frame_selector_->addItem("openarmx_right_link7_pico");
  connect(base_frame_selector_, &QComboBox::currentTextChanged, this, [this]() {
    if (!storing_table_ && loaded_trajectory_index_ >= 0) {
      (void)storeTable();
    }
  });
  connect(tool_frame_selector_, &QComboBox::currentTextChanged, this, [this]() {
    if (!storing_table_ && loaded_trajectory_index_ >= 0) {
      (void)storeTable();
    }
  });
  connect(right_base_frame_selector_, &QComboBox::currentTextChanged, this, [this]() {
    if (!storing_table_ && loaded_trajectory_index_ >= 0) {
      (void)storeTable();
    }
  });
  connect(right_tool_frame_selector_, &QComboBox::currentTextChanged, this, [this]() {
    if (!storing_table_ && loaded_trajectory_index_ >= 0) {
      (void)storeTable();
    }
  });
  mode_row_label_ = new QLabel;
  right_base_row_label_ = new QLabel;
  right_tool_row_label_ = new QLabel;
  frame->addRow(mode_row_label_, arm_selector_);
  frame->addRow("基座 Frame", base_frame_selector_);
  frame->addRow("工具 Frame", tool_frame_selector_);
  frame->addRow(right_base_row_label_, right_base_frame_selector_);
  frame->addRow(right_tool_row_label_, right_tool_frame_selector_);
  root->addLayout(frame);

  auto * trajectory_row = new QHBoxLayout;
  trajectory_list_ = new QListWidget;
  trajectory_list_->setObjectName("trajectory_list");
  trajectory_list_->setMinimumHeight(90);
  connect(trajectory_list_, &QListWidget::currentRowChanged,
    this, &CartesianTrajectoryPanel::selectTrajectory);
  auto * trajectory_buttons = new QVBoxLayout;
  trajectory_buttons->setSpacing(4);
  new_trajectory_button_ = new QPushButton;
  delete_trajectory_button_ = new QPushButton;
  rename_trajectory_button_ = new QPushButton;
  import_trajectory_button_ = new QPushButton;
  export_trajectory_button_ = new QPushButton;
  new_trajectory_button_->setObjectName("new_trajectory");
  delete_trajectory_button_->setObjectName("delete_trajectory");
  rename_trajectory_button_->setObjectName("rename_trajectory");
  import_trajectory_button_->setObjectName("import_trajectory");
  export_trajectory_button_->setObjectName("export_trajectory");
  connect(new_trajectory_button_, &QPushButton::clicked, this, &CartesianTrajectoryPanel::newTrajectory);
  connect(delete_trajectory_button_, &QPushButton::clicked, this, &CartesianTrajectoryPanel::deleteTrajectory);
  connect(rename_trajectory_button_, &QPushButton::clicked, this, &CartesianTrajectoryPanel::renameTrajectory);
  connect(import_trajectory_button_, &QPushButton::clicked, this, &CartesianTrajectoryPanel::importTrajectories);
  connect(export_trajectory_button_, &QPushButton::clicked, this, &CartesianTrajectoryPanel::exportTrajectories);
  trajectory_buttons->addWidget(new_trajectory_button_);
  trajectory_buttons->addWidget(delete_trajectory_button_);
  trajectory_buttons->addWidget(rename_trajectory_button_);
  trajectory_buttons->addWidget(import_trajectory_button_);
  trajectory_buttons->addWidget(export_trajectory_button_);
  trajectory_row->addWidget(trajectory_list_, 1);
  trajectory_row->addLayout(trajectory_buttons);
  root->addLayout(trajectory_row);

  point_table_ = new QTableWidget(0, 10);
  point_table_->setObjectName("point_table");
  point_table_->setMinimumHeight(140);
  point_table_->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
  point_table_->setHorizontalScrollBarPolicy(Qt::ScrollBarAsNeeded);
  point_table_->setHorizontalScrollMode(QAbstractItemView::ScrollPerPixel);
  point_table_->setEditTriggers(QAbstractItemView::DoubleClicked | QAbstractItemView::EditKeyPressed);
  connect(point_table_, &QTableWidget::itemChanged, this, [this]() {
    if (!storing_table_) {
      if (storeTable()) {
        setStatusBilingual("点位已更新", "Waypoint updated");
      }
    }
  });
  root->addWidget(point_table_, 1);

  auto * point_buttons = new QGridLayout;
  point_buttons->setSpacing(4);
  add_point_button_ = new QPushButton;
  add_dual_point_button_ = new QPushButton;
  delete_point_button_ = new QPushButton;
  move_up_button_ = new QPushButton;
  move_down_button_ = new QPushButton;
  add_point_button_->setObjectName("add_tf_point");
  add_dual_point_button_->setObjectName("add_dual_tf_point");
  delete_point_button_->setObjectName("delete_point");
  move_up_button_->setObjectName("move_point_up");
  move_down_button_->setObjectName("move_point_down");
  connect(add_point_button_, &QPushButton::clicked, this, &CartesianTrajectoryPanel::addActualTcp);
  connect(add_dual_point_button_, &QPushButton::clicked, this, &CartesianTrajectoryPanel::addDualPoint);
  connect(delete_point_button_, &QPushButton::clicked, this, &CartesianTrajectoryPanel::deletePoint);
  connect(move_up_button_, &QPushButton::clicked, this, &CartesianTrajectoryPanel::movePointUp);
  connect(move_down_button_, &QPushButton::clicked, this, &CartesianTrajectoryPanel::movePointDown);
  point_buttons->addWidget(add_point_button_, 0, 0, 1, 3);
  point_buttons->addWidget(add_dual_point_button_, 0, 0, 1, 3);
  point_buttons->addWidget(move_up_button_, 1, 0);
  point_buttons->addWidget(move_down_button_, 1, 1);
  point_buttons->addWidget(delete_point_button_, 1, 2);
  root->addLayout(point_buttons);

  auto * execution_buttons = new QGridLayout;
  execution_buttons->setSpacing(4);
  plan_button_ = new QPushButton;
  plan_button_->setObjectName("plan_trajectory");
  planned_execute_button_ = new QPushButton;
  planned_execute_button_->setObjectName("execute_planned_trajectory");
  planned_execute_button_->setEnabled(false);
  clear_preview_button_ = new QPushButton;
  clear_preview_button_->setObjectName("clear_preview");
  execute_button_ = new QPushButton;
  cancel_button_ = new QPushButton;
  execute_button_->setObjectName("execute_trajectory");
  cancel_button_->setObjectName("cancel_trajectory");
  connect(plan_button_, &QPushButton::clicked, this, &CartesianTrajectoryPanel::planTrajectory);
  connect(planned_execute_button_, &QPushButton::clicked,
    this, &CartesianTrajectoryPanel::executePlannedTrajectory);
  connect(clear_preview_button_, &QPushButton::clicked, this, &CartesianTrajectoryPanel::clearPreview);
  connect(execute_button_, &QPushButton::clicked, this, &CartesianTrajectoryPanel::executeTrajectory);
  connect(cancel_button_, &QPushButton::clicked, this, &CartesianTrajectoryPanel::cancelTrajectory);
  execution_buttons->addWidget(plan_button_, 0, 0, 1, 3);
  execution_buttons->addWidget(planned_execute_button_, 0, 3, 1, 3);
  execution_buttons->addWidget(execute_button_, 1, 0, 1, 3);
  execution_buttons->addWidget(clear_preview_button_, 1, 3, 1, 2);
  execution_buttons->addWidget(cancel_button_, 1, 5, 1, 1);
  root->addLayout(execution_buttons);

  auto * scale_row = new QHBoxLayout;
  speed_scale_label_ = new QLabel;
  scale_row->addWidget(speed_scale_label_);
  speed_scale_slider_ = new QSlider(Qt::Horizontal);
  speed_scale_slider_->setObjectName("speed_scale_slider");
  speed_scale_slider_->setRange(10, 500);
  speed_scale_slider_->setSingleStep(1);
  speed_scale_spin_ = new QDoubleSpinBox;
  speed_scale_spin_->setObjectName("speed_scale_spin");
  speed_scale_spin_->setRange(kMinSpeedScale, kMaxSpeedScale);
  speed_scale_spin_->setSingleStep(0.01);
  speed_scale_spin_->setDecimals(2);
  speed_scale_spin_->setSuffix("×");
  connect(speed_scale_slider_, &QSlider::valueChanged,
    this, &CartesianTrajectoryPanel::speedScaleSliderChanged);
  connect(speed_scale_slider_, &QSlider::sliderReleased, this, [this]() {
    if (!saveSettings()) {
      setStatusBilingual("速度倍率已更新，但设置写入失败",
                         "Speed scale updated, but failed to save settings", true);
    }
  });
  connect(speed_scale_spin_, qOverload<double>(&QDoubleSpinBox::valueChanged),
    this, &CartesianTrajectoryPanel::speedScaleChanged);
  connect(speed_scale_spin_, &QDoubleSpinBox::editingFinished, this, [this]() {
    if (!saveSettings()) {
      setStatusBilingual("速度倍率已更新，但设置写入失败",
                         "Speed scale updated, but failed to save settings", true);
    }
  });
  scale_row->addWidget(speed_scale_slider_, 1);
  scale_row->addWidget(speed_scale_spin_);
  root->addLayout(scale_row);

  speed_summary_label_ = new QLabel;
  speed_summary_label_->setObjectName("speed_summary_label");
  speed_summary_label_->setWordWrap(true);
  root->addWidget(speed_summary_label_);
  status_label_ = new QLabel;
  status_label_->setObjectName("status_label");
  status_label_->setWordWrap(true);
  root->addWidget(status_label_);

  auto * content_widget = new QWidget;
  content_widget->setLayout(root);
  auto * scroll_area = new QScrollArea;
  scroll_area->setWidget(content_widget);
  scroll_area->setWidgetResizable(true);
  scroll_area->setFrameShape(QFrame::NoFrame);
  scroll_area->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);

  auto * outer_layout = new QVBoxLayout;
  outer_layout->setContentsMargins(0, 0, 0, 0);
  outer_layout->addWidget(scroll_area);
  setLayout(outer_layout);

  setStatusBilingual("未初始化", "Not initialized");
  applyLanguage();
  modeChanged(arm_selector_->currentIndex());
}

void CartesianTrajectoryPanel::applyLanguage()
{
  if (title_label_) {
    title_label_->setText(trUi("Cartesian 轨迹", "Cartesian Trajectory"));
  }
  if (lang_button_) {
    lang_button_->setToolTip(trUi(
      "当前：中文（点击切换为英文）",
      "Current: English (Click for Chinese)"));
  }
  if (settings_button_) {
    settings_button_->setToolTip(trUi("速度设置", "Speed Settings"));
  }
  if (mode_row_label_) mode_row_label_->setText(trUi("轨迹模式", "Mode"));
  if (arm_selector_) {
    QSignalBlocker blocker(arm_selector_);
    arm_selector_->setItemText(0, trUi("左臂", "Left Arm"));
    arm_selector_->setItemText(1, trUi("右臂", "Right Arm"));
    arm_selector_->setItemText(2, trUi("双臂同步", "Dual-Arm Sync"));
  }
  if (right_base_row_label_) right_base_row_label_->setText(trUi("右臂基座 Frame", "Right Base Frame"));
  if (right_tool_row_label_) right_tool_row_label_->setText(trUi("右臂工具 Frame", "Right Tool Frame"));
  const bool dual = arm_selector_ && arm_selector_->currentData().toString() == "dual";
  if (frame_form_layout_) {
    if (auto * base_lbl = qobject_cast<QLabel *>(frame_form_layout_->labelForField(base_frame_selector_))) {
      base_lbl->setText(dual
        ? trUi("左臂基座 Frame", "Left Base Frame")
        : trUi("基座 Frame", "Base Frame"));
    }
    if (auto * tool_lbl = qobject_cast<QLabel *>(frame_form_layout_->labelForField(tool_frame_selector_))) {
      tool_lbl->setText(dual
        ? trUi("左臂工具 Frame", "Left Tool Frame")
        : trUi("工具 Frame", "Tool Frame"));
    }
  }
  if (new_trajectory_button_) new_trajectory_button_->setText(trUi("新建轨迹", "New"));
  if (delete_trajectory_button_) delete_trajectory_button_->setText(trUi("删除轨迹", "Delete"));
  if (rename_trajectory_button_) rename_trajectory_button_->setText(trUi("重命名", "Rename"));
  if (import_trajectory_button_) import_trajectory_button_->setText(trUi("导入轨迹…", "Import…"));
  if (export_trajectory_button_) export_trajectory_button_->setText(trUi("导出轨迹…", "Export…"));
  if (point_table_) {
    if (dual) {
      point_table_->setHorizontalHeaderLabels({
        trUi("名称", "Name"),
        trUi("左 X mm", "L X mm"), trUi("左 Y mm", "L Y mm"), trUi("左 Z mm", "L Z mm"),
        trUi("左 Rx deg", "L Rx deg"), trUi("左 Ry deg", "L Ry deg"), trUi("左 Rz deg", "L Rz deg"),
        trUi("左直线速度", "L Lin Speed"), trUi("左角速度", "L Ang Speed"),
        trUi("右 X mm", "R X mm"), trUi("右 Y mm", "R Y mm"), trUi("右 Z mm", "R Z mm"),
        trUi("右 Rx deg", "R Rx deg"), trUi("右 Ry deg", "R Ry deg"), trUi("右 Rz deg", "R Rz deg"),
        trUi("右直线速度", "R Lin Speed"), trUi("右角速度", "R Ang Speed"),
        trUi("段时长 s", "Seg Dur s")});
    } else {
      point_table_->setHorizontalHeaderLabels({
        trUi("名称", "Name"), "X mm", "Y mm", "Z mm", "Rx deg", "Ry deg", "Rz deg",
        trUi("直线速度 mm/s", "Lin Speed mm/s"),
        trUi("角速度 deg/s", "Ang Speed deg/s"),
        trUi("预计段时长 s", "Est. Dur s")});
    }
  }
  if (add_point_button_) add_point_button_->setText(trUi("添加当前工具 TF 点", "Add Current Tool TF Pose"));
  if (add_dual_point_button_) add_dual_point_button_->setText(trUi("同时添加左右工具 TF 点", "Add Both L/R Tool TF Poses"));
  if (delete_point_button_) delete_point_button_->setText(trUi("删除点", "Delete"));
  if (move_up_button_) move_up_button_->setText(trUi("上移", "Move Up"));
  if (move_down_button_) move_down_button_->setText(trUi("下移", "Move Down"));
  if (plan_button_) plan_button_->setText(trUi("生成仿真轨迹", "Plan Preview"));
  if (planned_execute_button_) planned_execute_button_->setText(trUi("执行已规划轨迹", "Execute Planned"));
  if (clear_preview_button_) clear_preview_button_->setText(trUi("清除预览", "Clear Preview"));
  if (execute_button_) execute_button_->setText(trUi("直接执行（无预览）", "Direct Execute (No Preview)"));
  if (cancel_button_) cancel_button_->setText(trUi("取消", "Cancel"));
  if (speed_scale_label_) speed_scale_label_->setText(trUi("执行倍率", "Speed Scale"));
  updatePlanButtonState();
  updateSpeedSummary();
  if (!last_status_zh_.isEmpty() || !last_status_en_.isEmpty()) {
    setStatus(trUi(last_status_zh_, last_status_en_), last_status_error_);
  }
}

void CartesianTrajectoryPanel::spinRos()
{
  if (executor_ && rclcpp::ok()) {
    executor_->spin_some();
    refreshToolFrames();
  }
}

void CartesianTrajectoryPanel::refreshToolFrames()
{
  if (!tf_buffer_ || !tool_frame_selector_ || !right_tool_frame_selector_) {
    return;
  }
  const auto now = std::chrono::steady_clock::now();
  const QString scan_key = arm_selector_->currentData().toString();
  if (scan_key == last_tool_frame_scan_arm_ && last_tool_frame_scan_time_.time_since_epoch().count() != 0 &&
    now - last_tool_frame_scan_time_ < std::chrono::seconds(1))
  {
    return;
  }

  std::vector<std::string> frame_ids;
  tf_buffer_->_getFrameStrings(frame_ids);
  auto refresh_selector = [this, &frame_ids](const QString & arm, QComboBox * selector,
      const char * saved_property) {
    const std::string prefix = "openarmx_" + arm.toStdString() + "_link7";
    std::set<QString> frames;
    for (const auto & frame : frame_ids) {
      auto ancestor = frame;
      for (std::size_t depth = 0; depth <= frame_ids.size(); ++depth) {
        if (ancestor == prefix) {
          frames.insert(QString::fromStdString(frame));
          break;
        }
        std::string parent;
        if (!tf_buffer_->_getParent(ancestor, tf2::TimePointZero, parent) || parent.empty()) {
          break;
        }
        ancestor = std::move(parent);
      }
      if (frame == prefix) {
        frames.insert(QString::fromStdString(frame));
      }
    }
    const QString default_frame = QString::fromStdString(prefix + "_pico");
    frames.insert(default_frame);
    const QString current = selector->currentText();
    const QString saved = selector->property(saved_property).toString();
    const QString preferred = !current.isEmpty() ? current : saved;
    QStringList options;
    for (const auto & frame : frames) {
      options.push_back(frame);
    }
    bool options_changed = options.size() != selector->count();
    for (int index = 0; !options_changed && index < selector->count(); ++index) {
      options_changed = options[index] != selector->itemText(index);
    }
    if (!options_changed) {
      return;
    }
    selector->blockSignals(true);
    selector->clear();
    selector->addItems(options);
    const QString selected = options.contains(preferred) ? preferred : default_frame;
    selector->setCurrentText(options.contains(selected) ? selected : options.front());
    selector->blockSignals(false);
  };
  const QString mode = arm_selector_->currentData().toString();
  if (mode == "dual") {
    refresh_selector("left", tool_frame_selector_, "left_saved_frame");
    refresh_selector("right", right_tool_frame_selector_, "right_saved_frame");
  } else if (mode == "left") {
    refresh_selector("left", tool_frame_selector_, "left_saved_frame");
  } else if (mode == "right") {
    refresh_selector("right", tool_frame_selector_, "right_saved_frame");
  }
  last_tool_frame_scan_arm_ = mode;
  last_tool_frame_scan_time_ = now;
}

QString CartesianTrajectoryPanel::selectedArm() const
{
  return arm_selector_->currentData().toString() == "right" ? "right" : "left";
}

void CartesianTrajectoryPanel::updatePlanButtonState()
{
  if (!plan_button_ || !arm_selector_) {
    return;
  }
  const bool dual = arm_selector_->currentData().toString() == "dual";
  plan_button_->setEnabled(!dual && !planning_in_flight_);
  if (dual) {
    plan_button_->setToolTip(trUi(
      "双臂同步模式不支持单组 MoveIt 笛卡尔路径预览；请直接执行双臂轨迹或切换单臂模式",
      "Dual-arm sync does not support single-group MoveIt preview; use Direct Execute or single-arm mode"));
  } else if (planning_in_flight_) {
    plan_button_->setToolTip(trUi("正在规划仿真轨迹，请稍候...", "Planning preview trajectory, please wait..."));
  } else {
    plan_button_->setToolTip(trUi(
      "使用 MoveIt compute_cartesian_path 生成单臂仿真预览轨迹",
      "Generate single-arm preview trajectory via MoveIt compute_cartesian_path"));
  }
}

void CartesianTrajectoryPanel::modeChanged(int index)
{
  const bool dual = arm_selector_->itemData(index).toString() == "dual";
  base_frame_selector_->setVisible(true);
  tool_frame_selector_->setVisible(true);
  if (frame_form_layout_) {
    if (auto * base_lbl = qobject_cast<QLabel *>(frame_form_layout_->labelForField(base_frame_selector_))) {
      base_lbl->setVisible(true);
      base_lbl->setText(dual
        ? trUi("左臂基座 Frame", "Left Base Frame")
        : trUi("基座 Frame", "Base Frame"));
    }
    if (auto * tool_lbl = qobject_cast<QLabel *>(frame_form_layout_->labelForField(tool_frame_selector_))) {
      tool_lbl->setVisible(true);
      tool_lbl->setText(dual
        ? trUi("左臂工具 Frame", "Left Tool Frame")
        : trUi("工具 Frame", "Tool Frame"));
    }
    if (auto * r_base_lbl = frame_form_layout_->labelForField(right_base_frame_selector_)) {
      r_base_lbl->setVisible(dual);
    }
    if (auto * r_tool_lbl = frame_form_layout_->labelForField(right_tool_frame_selector_)) {
      r_tool_lbl->setVisible(dual);
    }
  }
  right_base_frame_selector_->setVisible(dual);
  right_tool_frame_selector_->setVisible(dual);
  if (add_point_button_) {
    add_point_button_->setVisible(!dual);
  }
  if (add_dual_point_button_) {
    add_dual_point_button_->setVisible(dual);
  }
  if (dual) {
    invalidatePreview();
  }
  updatePlanButtonState();

  const bool previous_storing_table = storing_table_;
  storing_table_ = true;
  if (dual) {
    point_table_->setColumnCount(kDualColumnCount);
    point_table_->setHorizontalHeaderLabels({
      trUi("名称", "Name"),
      trUi("左 X mm", "L X mm"), trUi("左 Y mm", "L Y mm"), trUi("左 Z mm", "L Z mm"),
      trUi("左 Rx deg", "L Rx deg"), trUi("左 Ry deg", "L Ry deg"), trUi("左 Rz deg", "L Rz deg"),
      trUi("左直线速度", "L Lin Speed"), trUi("左角速度", "L Ang Speed"),
      trUi("右 X mm", "R X mm"), trUi("右 Y mm", "R Y mm"), trUi("右 Z mm", "R Z mm"),
      trUi("右 Rx deg", "R Rx deg"), trUi("右 Ry deg", "R Ry deg"), trUi("右 Rz deg", "R Rz deg"),
      trUi("右直线速度", "R Lin Speed"), trUi("右角速度", "R Ang Speed"),
      trUi("段时长 s", "Seg Dur s")});
  } else {
    point_table_->setColumnCount(10);
    point_table_->setHorizontalHeaderLabels({
      trUi("名称", "Name"), "X mm", "Y mm", "Z mm", "Rx deg", "Ry deg", "Rz deg",
      trUi("直线速度 mm/s", "Lin Speed mm/s"),
      trUi("角速度 deg/s", "Ang Speed deg/s"),
      trUi("预计段时长 s", "Est. Dur s")});
  }
  storing_table_ = previous_storing_table;
  if (!storing_table_ && loaded_trajectory_index_ >= 0) {
    loadSelectedTrajectory();
  }
}

QString CartesianTrajectoryPanel::selectedBaseFrame() const
{
  return base_frame_selector_->currentText().trimmed();
}

QString CartesianTrajectoryPanel::selectedToolFrame() const
{
  return tool_frame_selector_->currentText().trimmed();
}

geometry_msgs::msg::Pose CartesianTrajectoryPanel::fromTransform(
  const geometry_msgs::msg::Transform & transform)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = transform.translation.x;
  pose.position.y = transform.translation.y;
  pose.position.z = transform.translation.z;
  pose.orientation = transform.rotation;
  return pose;
}

bool CartesianTrajectoryPanel::actualPose(geometry_msgs::msg::Pose & pose) const
{
  return actualPoseFor(selectedBaseFrame(), selectedToolFrame(), pose);
}

bool CartesianTrajectoryPanel::actualPoseFor(
  const QString & base, const QString & tool, geometry_msgs::msg::Pose & pose) const
{
  if (!tf_buffer_ || base.trimmed().isEmpty() || tool.trimmed().isEmpty()) {
    return false;
  }
  try {
    pose = fromTransform(tf_buffer_->lookupTransform(
      base.toStdString(), tool.toStdString(), tf2::TimePointZero).transform);
    return validPose(pose);
  } catch (const tf2::TransformException &) {
    return false;
  }
}

void CartesianTrajectoryPanel::setStatus(const QString & text, bool error)
{
  if (status_label_->text() != text) {
    status_label_->setText(text);
  }
  const QString css = error ? "QLabel { color: #b71c1c; }" : "";
  if (status_label_->styleSheet() != css) {
    status_label_->setStyleSheet(css);
  }
}

void CartesianTrajectoryPanel::setStatusBilingual(const QString & zh, const QString & en, bool error)
{
  last_status_zh_ = zh;
  last_status_en_ = en;
  last_status_error_ = error;
  setStatus(trUi(zh, en), error);
}

void CartesianTrajectoryPanel::updateTrajectoryList()
{
  const QString current_name = trajectory_list_->currentItem() ?
    trajectory_list_->currentItem()->text() : QString();
  trajectory_list_->blockSignals(true);
  trajectory_list_->clear();
  for (const auto & trajectory : trajectories_) {
    trajectory_list_->addItem(trajectory.name);
  }
  trajectory_list_->blockSignals(false);
  int selected_row = -1;
  if (!current_name.isEmpty()) {
    const auto matches = trajectory_list_->findItems(current_name, Qt::MatchExactly);
    if (!matches.empty()) {
      selected_row = trajectory_list_->row(matches.front());
    }
  }
  if (selected_row < 0 && !trajectories_.empty()) {
    selected_row = std::clamp(loaded_trajectory_index_, 0,
      static_cast<int>(trajectories_.size()) - 1);
  }
  if (selected_row >= 0) {
    trajectory_list_->setCurrentRow(selected_row);
    loadSelectedTrajectory();
  }
}

void CartesianTrajectoryPanel::loadSelectedTrajectory()
{
  storing_table_ = true;
  point_table_->setRowCount(0);
  const int row = trajectory_list_->currentRow();
  loaded_trajectory_index_ = row;
  if (row >= 0 && row < static_cast<int>(trajectories_.size())) {
    const auto & trajectory = trajectories_[row];
    if (trajectory.mode == "dual") {
      arm_selector_->setCurrentIndex(2);
    } else if (trajectory.arm == "left" || trajectory.arm == "right") {
      arm_selector_->setCurrentIndex(trajectory.arm == "right" ? 1 : 0);
    }
    if (!trajectory.base_frame.isEmpty()) {
      base_frame_selector_->setCurrentText(trajectory.base_frame);
    }
    if (!trajectory.tool_frame.isEmpty()) {
      tool_frame_selector_->setCurrentText(trajectory.tool_frame);
    }
    if (!trajectory.left_base_frame.isEmpty()) {
      base_frame_selector_->setCurrentText(trajectory.left_base_frame);
    }
    if (!trajectory.left_tool_frame.isEmpty()) {
      tool_frame_selector_->setCurrentText(trajectory.left_tool_frame);
    }
    if (!trajectory.right_base_frame.isEmpty()) {
      right_base_frame_selector_->setCurrentText(trajectory.right_base_frame);
    }
    if (!trajectory.right_tool_frame.isEmpty()) {
      right_tool_frame_selector_->setCurrentText(trajectory.right_tool_frame);
    }
    if (trajectory.mode == "dual") {
      const std::size_t point_count = std::max(
        trajectory.left_points.size(), trajectory.right_points.size());
      for (std::size_t index = 0; index < point_count; ++index) {
        const int point_row = point_table_->rowCount();
        point_table_->insertRow(point_row);
        if (index < trajectory.left_points.size()) {
          setPoseRowAt(point_table_, point_row, kDualLeftOffset, trajectory.left_points[index]);
        }
        if (index < trajectory.right_points.size()) {
          setPoseRowAt(point_table_, point_row, kDualRightOffset, trajectory.right_points[index]);
        }
        auto * name = new QTableWidgetItem(
          index < trajectory.left_points.size() ? trajectory.left_points[index].name :
          (index < trajectory.right_points.size() ? trajectory.right_points[index].name :
          QString("point_%1").arg(index + 1)));
        point_table_->setItem(point_row, 0, name);
        auto * duration = new QTableWidgetItem("—");
        duration->setFlags(duration->flags() & ~Qt::ItemIsEditable);
        point_table_->setItem(point_row, kDualDuration, duration);
      }
    } else {
      for (const auto & point : trajectory.points) {
        const int point_row = point_table_->rowCount();
        point_table_->insertRow(point_row);
        setPoseRow(point_table_, point_row, point);
      }
    }
  }
  storing_table_ = false;
  refreshTimingDisplay();
}

bool CartesianTrajectoryPanel::storeTable()
{
  const int row = loaded_trajectory_index_;
  if (row < 0 || row >= static_cast<int>(trajectories_.size())) {
    return true;
  }
  auto & trajectory = trajectories_[row];
  trajectory.mode = arm_selector_->currentData().toString();
  if (trajectory.mode == "dual") {
    trajectory.left_points.clear();
    trajectory.right_points.clear();
    for (int table_row = 0; table_row < point_table_->rowCount(); ++table_row) {
      Point left_point;
      Point right_point;
      QString error;
      if (!readPoseRowAt(point_table_, table_row, kDualLeftOffset, left_point, error) ||
        !readPoseRowAt(point_table_, table_row, kDualRightOffset, right_point, error)) {
        setStatusBilingual(
          QString("第 %1 行双臂点无效：%2").arg(table_row + 1).arg(error),
          QString("Row %1 dual-arm waypoint invalid: %2").arg(table_row + 1).arg(error), true);
        return false;
      }
      const auto * name_item = point_table_->item(table_row, 0);
      const QString name = name_item ? name_item->text().trimmed() : QString("point_%1").arg(table_row + 1);
      left_point.name = name;
      right_point.name = name;
      trajectory.left_points.push_back(left_point);
      trajectory.right_points.push_back(right_point);
    }
    trajectory.left_base_frame = base_frame_selector_->currentText();
    trajectory.left_tool_frame = tool_frame_selector_->currentText();
    trajectory.right_base_frame = right_base_frame_selector_->currentText();
    trajectory.right_tool_frame = right_tool_frame_selector_->currentText();
  } else {
    std::vector<Point> points;
    for (int table_row = 0; table_row < point_table_->rowCount(); ++table_row) {
      Point point;
      QString error;
      if (!readPoseRow(point_table_, table_row, point, error)) {
        setStatusBilingual(
          QString("第 %1 行无效：%2").arg(table_row + 1).arg(error),
          QString("Row %1 invalid: %2").arg(table_row + 1).arg(error), true);
        return false;
      }
      points.push_back(point);
    }
    trajectory.points = std::move(points);
    trajectory.arm = selectedArm();
    trajectory.base_frame = selectedBaseFrame();
    trajectory.tool_frame = selectedToolFrame();
  }
  if (!saveTrajectoryLibrary()) {
    setStatusBilingual(
      "配置写入失败，轨迹更改尚未保存",
      "Failed to write config; trajectory changes not saved", true);
    return false;
  }
  invalidatePreview();
  refreshTimingDisplay();
  return true;
}

void CartesianTrajectoryPanel::setPoseRow(QTableWidget * table, int row, const Point & point)
{
  auto set = [table, row](int column, const QString & text) {
      table->setItem(row, column, new QTableWidgetItem(text));
    };
  tf2::Quaternion quaternion;
  tf2::fromMsg(point.pose.orientation, quaternion);
  quaternion.normalize();
  double roll, pitch, yaw;
  tf2::Matrix3x3(quaternion).getRPY(roll, pitch, yaw);
  set(kColName, point.name);
  setPoseRowAt(table, row, 1, point);
  auto * duration = new QTableWidgetItem("—");
  duration->setFlags(duration->flags() & ~Qt::ItemIsEditable);
  table->setItem(row, kColDuration, duration);
}

void CartesianTrajectoryPanel::setPoseRowAt(
  QTableWidget * table, int row, int offset, const Point & point)
{
  auto set = [table, row](int column, const QString & text) {
      table->setItem(row, column, new QTableWidgetItem(text));
    };
  if (!point.enabled) {
    for (int column = offset; column < offset + 8; ++column) {
      set(column, "");
    }
    return;
  }
  tf2::Quaternion quaternion;
  tf2::fromMsg(point.pose.orientation, quaternion);
  quaternion.normalize();
  double roll, pitch, yaw;
  tf2::Matrix3x3(quaternion).getRPY(roll, pitch, yaw);
  set(offset, QString::number(point.pose.position.x * 1000.0, 'f', 3));
  set(offset + 1, QString::number(point.pose.position.y * 1000.0, 'f', 3));
  set(offset + 2, QString::number(point.pose.position.z * 1000.0, 'f', 3));
  set(offset + 3, QString::number(roll * 180.0 / M_PI, 'f', 3));
  set(offset + 4, QString::number(pitch * 180.0 / M_PI, 'f', 3));
  set(offset + 5, QString::number(yaw * 180.0 / M_PI, 'f', 3));
  set(offset + 6, QString::number(point.linear_speed_mm_s, 'f', 1));
  set(offset + 7, QString::number(point.angular_speed_deg_s, 'f', 1));
}

bool CartesianTrajectoryPanel::readPoseRow(
  QTableWidget * table, int row, Point & point, QString & error)
{
  auto text = [table, row](int column) {
      const auto * item = table->item(row, column);
      return item ? item->text().trimmed() : QString();
    };
  point.name = text(kColName);
  if (point.name.isEmpty()) {
    point.name = QString("point_%1").arg(row + 1);
  }
  bool ok = false;
  const double x = text(kColX).toDouble(&ok);
  if (!ok) { error = "X 不是数字"; return false; }
  const double y = text(kColY).toDouble(&ok);
  if (!ok) { error = "Y 不是数字"; return false; }
  const double z = text(kColZ).toDouble(&ok);
  if (!ok) { error = "Z 不是数字"; return false; }
  const double roll = text(kColRoll).toDouble(&ok);
  if (!ok) { error = "Rx 不是数字"; return false; }
  const double pitch = text(kColPitch).toDouble(&ok);
  if (!ok) { error = "Ry 不是数字"; return false; }
  const double yaw = text(kColYaw).toDouble(&ok);
  if (!ok) { error = "Rz 不是数字"; return false; }
  point.pose.position.x = x / 1000.0;
  point.pose.position.y = y / 1000.0;
  point.pose.position.z = z / 1000.0;
  tf2::Quaternion quaternion;
  quaternion.setRPY(roll * M_PI / 180.0, pitch * M_PI / 180.0, yaw * M_PI / 180.0);
  point.pose.orientation = tf2::toMsg(quaternion);
  point.linear_speed_mm_s = text(kColLinearSpeed).toDouble(&ok);
  if (!ok) { error = "直线速度不是数字"; return false; }
  point.angular_speed_deg_s = text(kColAngularSpeed).toDouble(&ok);
  if (!ok) { error = "角速度不是数字"; return false; }
  if (!validSpeed(point.linear_speed_mm_s, point.angular_speed_deg_s)) {
    error = "速度必须在直线 1–500 mm/s、角速度 0.1–180 deg/s 范围内";
    return false;
  }
  if (!validPose(point.pose)) {
    error = "位姿不是有限值或姿态无效";
    return false;
  }
  return true;
}

bool CartesianTrajectoryPanel::readPoseRowAt(
  QTableWidget * table, int row, int offset, Point & point, QString & error)
{
  auto text = [table, row](int column) {
      const auto * item = table->item(row, column);
      return item ? item->text().trimmed() : QString();
    };
  bool any = false;
  for (int column = offset; column < offset + 8; ++column) {
    any = any || !text(column).isEmpty();
  }
  if (!any) {
    point.enabled = false;
    return true;
  }
  point.enabled = true;
  bool ok = false;
  const double x = text(offset).toDouble(&ok);
  if (!ok) { error = "X 不是数字"; return false; }
  const double y = text(offset + 1).toDouble(&ok);
  if (!ok) { error = "Y 不是数字"; return false; }
  const double z = text(offset + 2).toDouble(&ok);
  if (!ok) { error = "Z 不是数字"; return false; }
  const double roll = text(offset + 3).toDouble(&ok);
  if (!ok) { error = "Rx 不是数字"; return false; }
  const double pitch = text(offset + 4).toDouble(&ok);
  if (!ok) { error = "Ry 不是数字"; return false; }
  const double yaw = text(offset + 5).toDouble(&ok);
  if (!ok) { error = "Rz 不是数字"; return false; }
  point.pose.position.x = x / 1000.0;
  point.pose.position.y = y / 1000.0;
  point.pose.position.z = z / 1000.0;
  tf2::Quaternion quaternion;
  quaternion.setRPY(roll * M_PI / 180.0, pitch * M_PI / 180.0, yaw * M_PI / 180.0);
  point.pose.orientation = tf2::toMsg(quaternion);
  point.linear_speed_mm_s = text(offset + 6).toDouble(&ok);
  if (!ok) { error = "直线速度不是数字"; return false; }
  point.angular_speed_deg_s = text(offset + 7).toDouble(&ok);
  if (!ok) { error = "角速度不是数字"; return false; }
  if (!validSpeed(point.linear_speed_mm_s, point.angular_speed_deg_s) || !validPose(point.pose)) {
    error = "速度或位姿无效";
    return false;
  }
  return true;
}

void CartesianTrajectoryPanel::selectTrajectory(int row)
{
  if (!storeTable()) {
    trajectory_list_->blockSignals(true);
    trajectory_list_->setCurrentRow(loaded_trajectory_index_);
    trajectory_list_->blockSignals(false);
    return;
  }
  if (row >= 0 && row < static_cast<int>(trajectories_.size())) {
    loadSelectedTrajectory();
  }
}

void CartesianTrajectoryPanel::newTrajectory()
{
  if (!storeTable()) return;
  Trajectory trajectory;
  trajectory.name = QString("trajectory_%1").arg(trajectories_.size() + 1);
  trajectory.mode = arm_selector_->currentData().toString();
  if (trajectory.mode == "dual") {
    trajectory.left_base_frame = base_frame_selector_->currentText();
    trajectory.left_tool_frame = tool_frame_selector_->currentText();
    trajectory.right_base_frame = right_base_frame_selector_->currentText();
    trajectory.right_tool_frame = right_tool_frame_selector_->currentText();
  } else {
    trajectory.arm = selectedArm();
    trajectory.base_frame = selectedBaseFrame();
    trajectory.tool_frame = selectedToolFrame();
  }
  trajectories_.push_back(std::move(trajectory));
  updateTrajectoryList();
  trajectory_list_->setCurrentRow(static_cast<int>(trajectories_.size()) - 1);
  markChanged();
}

void CartesianTrajectoryPanel::deleteTrajectory()
{
  if (!storeTable()) return;
  if (trajectories_.size() <= 1) {
    setStatusBilingual("至少保留一条轨迹", "Keep at least one trajectory", true);
    return;
  }
  const int row = trajectory_list_->currentRow();
  if (row < 0 || row >= static_cast<int>(trajectories_.size())) return;
  QMessageBox confirmation(
    QMessageBox::Question,
    trUi("确认删除轨迹", "Confirm Delete Trajectory"),
    trUi("确定删除轨迹“%1”及其全部点吗？", "Delete trajectory \"%1\" and all its waypoints?")
      .arg(trajectories_[row].name),
    QMessageBox::Yes | QMessageBox::No, this);
  confirmation.setDefaultButton(QMessageBox::Yes);
  confirmation.setEscapeButton(QMessageBox::No);
  if (confirmation.exec() != QMessageBox::Yes) return;
  trajectories_.erase(trajectories_.begin() + row);
  loaded_trajectory_index_ = std::min(row, static_cast<int>(trajectories_.size()) - 1);
  updateTrajectoryList();
  markChanged();
}

void CartesianTrajectoryPanel::renameTrajectory()
{
  if (!storeTable()) return;
  const int row = trajectory_list_->currentRow();
  if (row < 0) return;
  bool accepted = false;
  const QString name = QInputDialog::getText(
    this, trUi("重命名轨迹", "Rename Trajectory"), trUi("名称", "Name"),
    QLineEdit::Normal, trajectories_[row].name, &accepted).trimmed();
  if (!accepted || name.isEmpty()) return;
  trajectories_[row].name = name;
  updateTrajectoryList();
  trajectory_list_->setCurrentRow(row);
  markChanged();
}

void CartesianTrajectoryPanel::addPoint(const geometry_msgs::msg::Pose & pose)
{
  const int row = loaded_trajectory_index_;
  if (row < 0 || row >= static_cast<int>(trajectories_.size()) || !storeTable()) return;
  Point point;
  point.name = QString("point_%1").arg(trajectories_[row].points.size() + 1);
  point.pose = pose;
  point.linear_speed_mm_s = settings_.default_linear_speed_mm_s;
  point.angular_speed_deg_s = settings_.default_angular_speed_deg_s;
  trajectories_[row].points.push_back(point);
  loadSelectedTrajectory();
  markChanged();
  setStatusBilingual("已添加当前工具 TF 点", "Added current tool TF pose");
}

void CartesianTrajectoryPanel::addActualTcp()
{
  geometry_msgs::msg::Pose pose;
  if (!actualPose(pose)) {
    setStatusBilingual("TF 无法获取当前工具 Frame", "TF failed to resolve current tool frame", true);
    return;
  }
  addPoint(pose);
}

void CartesianTrajectoryPanel::addDualPoint()
{
  if (arm_selector_->currentData().toString() != "dual") {
    setStatusBilingual("请先选择双臂同步模式", "Select Dual-Arm Sync mode first", true);
    return;
  }
  const int row = loaded_trajectory_index_;
  if (row < 0 || row >= static_cast<int>(trajectories_.size()) || !storeTable()) return;
  geometry_msgs::msg::Pose left_pose;
  geometry_msgs::msg::Pose right_pose;
  if (!actualPoseFor(base_frame_selector_->currentText(), tool_frame_selector_->currentText(), left_pose) ||
    !actualPoseFor(right_base_frame_selector_->currentText(), right_tool_frame_selector_->currentText(), right_pose)) {
    setStatusBilingual(
      "无法同时获取左右工具 Frame 的 TF",
      "Failed to resolve TF for both left and right tool frames", true);
    return;
  }
  Point left;
  left.name = QString("point_%1").arg(trajectories_[row].left_points.size() + 1);
  left.pose = left_pose;
  left.linear_speed_mm_s = settings_.default_linear_speed_mm_s;
  left.angular_speed_deg_s = settings_.default_angular_speed_deg_s;
  Point right = left;
  right.pose = right_pose;
  trajectories_[row].mode = "dual";
  trajectories_[row].left_points.push_back(left);
  trajectories_[row].right_points.push_back(right);
  loadSelectedTrajectory();
  markChanged();
  setStatusBilingual("已同时添加左右工具 TF 点", "Added both left and right tool TF poses");
}

void CartesianTrajectoryPanel::deletePoint()
{
  const int point_row = point_table_->currentRow();
  const int trajectory_row = loaded_trajectory_index_;
  if (point_row < 0 || trajectory_row < 0 || trajectory_row >= static_cast<int>(trajectories_.size())) return;
  if (!storeTable()) return;
  auto & trajectory = trajectories_[trajectory_row];
  const bool dual = trajectory.mode == "dual";
  const int point_count = dual ? static_cast<int>(std::max(
    trajectory.left_points.size(), trajectory.right_points.size())) :
    static_cast<int>(trajectory.points.size());
  if (point_row >= point_count) return;
  const auto * name_item = point_table_->item(point_row, kColName);
  const QString point_name = name_item ? name_item->text() : QString("point_%1").arg(point_row + 1);
  QMessageBox confirmation(
    QMessageBox::Question,
    trUi("确认删除点", "Confirm Delete Waypoint"),
    trUi("确定删除轨迹“%1”中的点“%2”吗？", "Delete waypoint \"%2\" from trajectory \"%1\"?")
      .arg(trajectory.name, point_name),
    QMessageBox::Yes | QMessageBox::No, this);
  confirmation.setDefaultButton(QMessageBox::Yes);
  confirmation.setEscapeButton(QMessageBox::No);
  if (confirmation.exec() != QMessageBox::Yes) return;
  if (dual) {
    if (point_row < static_cast<int>(trajectory.left_points.size())) {
      trajectory.left_points.erase(trajectory.left_points.begin() + point_row);
    }
    if (point_row < static_cast<int>(trajectory.right_points.size())) {
      trajectory.right_points.erase(trajectory.right_points.begin() + point_row);
    }
  } else {
    trajectory.points.erase(trajectory.points.begin() + point_row);
  }
  loadSelectedTrajectory();
  markChanged();
}

void CartesianTrajectoryPanel::movePointUp()
{
  const int row = point_table_->currentRow();
  const int trajectory_row = loaded_trajectory_index_;
  if (row <= 0 || trajectory_row < 0 || trajectory_row >= static_cast<int>(trajectories_.size())) return;
  if (!storeTable()) return;
  auto & trajectory = trajectories_[trajectory_row];
  if (trajectory.mode == "dual") {
    const int count = static_cast<int>(std::max(
      trajectory.left_points.size(), trajectory.right_points.size()));
    if (row >= count) return;
    if (row < static_cast<int>(trajectory.left_points.size())) {
      std::swap(trajectory.left_points[row - 1], trajectory.left_points[row]);
    }
    if (row < static_cast<int>(trajectory.right_points.size())) {
      std::swap(trajectory.right_points[row - 1], trajectory.right_points[row]);
    }
  } else {
    auto & points = trajectory.points;
    if (row >= static_cast<int>(points.size())) return;
    std::swap(points[row - 1], points[row]);
  }
  loadSelectedTrajectory();
  point_table_->setCurrentCell(row - 1, kColName);
  markChanged();
}

void CartesianTrajectoryPanel::movePointDown()
{
  const int row = point_table_->currentRow();
  const int trajectory_row = loaded_trajectory_index_;
  if (row < 0 || trajectory_row < 0 || trajectory_row >= static_cast<int>(trajectories_.size())) return;
  if (!storeTable()) return;
  auto & trajectory = trajectories_[trajectory_row];
  if (trajectory.mode == "dual") {
    const int count = static_cast<int>(std::max(
      trajectory.left_points.size(), trajectory.right_points.size()));
    if (row + 1 >= count) return;
    if (row + 1 < static_cast<int>(trajectory.left_points.size())) {
      std::swap(trajectory.left_points[row], trajectory.left_points[row + 1]);
    }
    if (row + 1 < static_cast<int>(trajectory.right_points.size())) {
      std::swap(trajectory.right_points[row], trajectory.right_points[row + 1]);
    }
  } else {
    auto & points = trajectory.points;
    if (row + 1 >= static_cast<int>(points.size())) return;
    std::swap(points[row], points[row + 1]);
  }
  loadSelectedTrajectory();
  point_table_->setCurrentCell(row + 1, kColName);
  markChanged();
}

void CartesianTrajectoryPanel::armChanged(int index)
{
  const bool previous_storing_table = storing_table_;
  storing_table_ = true;
  const QString mode = arm_selector_->itemData(index).toString();
  const QString target_tool_arm = (mode == "right") ? "right" : "left";
  if (target_tool_arm != current_tool_selector_arm_) {
    const char * previous_property =
      (current_tool_selector_arm_ == "right") ? "right_saved_frame" : "left_saved_frame";
    tool_frame_selector_->setProperty(previous_property, tool_frame_selector_->currentText());
    current_tool_selector_arm_ = target_tool_arm;
    const bool right = (target_tool_arm == "right");
    const QStringList options = right ?
      QStringList{"openarmx_right_link7_pico"} : QStringList{"openarmx_left_link7_pico"};
    const char * next_property = right ? "right_saved_frame" : "left_saved_frame";
    const QString saved_frame = tool_frame_selector_->property(next_property).toString();
    tool_frame_selector_->clear();
    tool_frame_selector_->addItems(options);
    tool_frame_selector_->setCurrentText(saved_frame.isEmpty() ? options.front() : saved_frame);
  }
  storing_table_ = previous_storing_table;
  if (node_) {
    const bool right = selectedArm() == "right";
    action_client_ = right ? right_action_client_ : left_action_client_;
    joint_action_client_ = right ? right_joint_action_client_ : left_joint_action_client_;
  }
  invalidatePreview();
  updatePlanButtonState();
  last_tool_frame_scan_arm_.clear();
  last_tool_frame_scan_time_ = {};
  refreshToolFrames();
  if (!storing_table_ && loaded_trajectory_index_ >= 0) {
    (void)storeTable();
  }
}

void CartesianTrajectoryPanel::executeTrajectory()
{
  if (!storeTable()) return;
  const int row = loaded_trajectory_index_;
  if (row < 0 || row >= static_cast<int>(trajectories_.size())) {
    setStatusBilingual("轨迹没有点", "Trajectory has no waypoints", true);
    return;
  }
  const auto & trajectory = trajectories_[row];
  if (trajectory.mode == "dual") {
    if (trajectory.left_points.empty() || trajectory.right_points.empty() ||
      !left_action_client_ || !right_action_client_ ||
      !left_action_client_->action_server_is_ready() ||
      !right_action_client_->action_server_is_ready()) {
      setStatusBilingual(
        "双臂 Cartesian action server 不在线，或双臂轨迹为空",
        "Dual-arm Cartesian action servers offline or trajectory empty", true);
      return;
    }
    Action::Goal left_goal;
    Action::Goal right_goal;
    double left_duration = 0.0;
    double right_duration = 0.0;
    double left_linear = 0.0;
    double right_linear = 0.0;
    double left_angular = 0.0;
    double right_angular = 0.0;
    QString error;
    if (!buildGoalFor("left", trajectory.left_base_frame, trajectory.left_tool_frame,
      trajectory.left_points, left_goal, left_duration, left_linear, left_angular, error) ||
      !buildGoalFor("right", trajectory.right_base_frame, trajectory.right_tool_frame,
      trajectory.right_points, right_goal, right_duration, right_linear, right_angular, error)) {
      setStatus(error, true);
      return;
    }
    QMessageBox confirmation(
      QMessageBox::Question,
      trUi("确认执行双臂笛卡尔轨迹", "Confirm Dual-Arm Execution"),
      trUi(
        "即将同步执行双臂轨迹“%1”，预计 %2 秒。执行期间请勿同时使用 MoveIt 执行、JTC 轨迹、VR/IK 或其他控制源操作左右机械臂。确认执行吗？",
        "Execute dual-arm trajectory \"%1\" (est. %2 s)? Do not send concurrent MoveIt/JTC/VR/IK commands during execution.")
        .arg(trajectory.name).arg(std::max(left_duration, right_duration), 0, 'f', 2),
      QMessageBox::Yes | QMessageBox::No, this);
    confirmation.setDefaultButton(QMessageBox::Yes);
    confirmation.setEscapeButton(QMessageBox::No);
    if (confirmation.exec() != QMessageBox::Yes) {
      setStatusBilingual("已取消执行", "Execution canceled");
      return;
    }
    dual_left_done_ = false;
    dual_right_done_ = false;
    dual_success_ = true;
    QPointer<CartesianTrajectoryPanel> guard(this);
    rclcpp_action::Client<Action>::SendGoalOptions left_options;
    left_options.goal_response_callback = [guard](GoalHandle::SharedPtr handle) {
      if (!guard) return;
      guard->goal_handle_ = handle;
      if (!handle) {
        guard->dual_success_ = false;
        guard->dual_left_done_ = true;
        guard->setStatusBilingual(
          "左臂 Cartesian action goal 被拒绝",
          "Left-arm Cartesian action goal rejected", true);
      }
    };
    left_options.feedback_callback = [guard](GoalHandle::SharedPtr,
        const std::shared_ptr<const Action::Feedback> feedback) {
      if (!guard || !feedback) return;
      guard->setStatusBilingual(
        QString("双臂执行中，左臂 %1/%2，误差 %3 mm")
          .arg(feedback->current_point).arg(feedback->total_points)
          .arg(feedback->position_error * 1000.0, 0, 'f', 2),
        QString("Dual executing: Left %1/%2, err %3 mm")
          .arg(feedback->current_point).arg(feedback->total_points)
          .arg(feedback->position_error * 1000.0, 0, 'f', 2));
    };
    left_options.result_callback = [guard](const GoalHandle::WrappedResult & result) {
      if (!guard) return;
      guard->dual_left_done_ = true;
      guard->dual_success_ = guard->dual_success_ &&
        result.code == rclcpp_action::ResultCode::SUCCEEDED &&
        result.result && result.result->error_code == 0;
      if (guard->dual_right_done_) {
        if (guard->dual_success_) {
          guard->setStatusBilingual("双臂轨迹执行完成", "Dual-arm trajectory completed", false);
        } else {
          guard->setStatusBilingual("双臂轨迹执行失败", "Dual-arm trajectory failed", true);
        }
      }
      guard->goal_handle_.reset();
    };
    rclcpp_action::Client<Action>::SendGoalOptions right_options;
    right_options.goal_response_callback = [guard](GoalHandle::SharedPtr handle) {
      if (!guard) return;
      guard->right_goal_handle_ = handle;
      if (!handle) {
        guard->dual_success_ = false;
        guard->dual_right_done_ = true;
        guard->setStatusBilingual(
          "右臂 Cartesian action goal 被拒绝",
          "Right-arm Cartesian action goal rejected", true);
      }
    };
    right_options.feedback_callback = [guard](GoalHandle::SharedPtr,
        const std::shared_ptr<const Action::Feedback> feedback) {
      if (!guard || !feedback) return;
      guard->setStatusBilingual(
        QString("双臂执行中，右臂 %1/%2，误差 %3 mm")
          .arg(feedback->current_point).arg(feedback->total_points)
          .arg(feedback->position_error * 1000.0, 0, 'f', 2),
        QString("Dual executing: Right %1/%2, err %3 mm")
          .arg(feedback->current_point).arg(feedback->total_points)
          .arg(feedback->position_error * 1000.0, 0, 'f', 2));
    };
    right_options.result_callback = [guard](const GoalHandle::WrappedResult & result) {
      if (!guard) return;
      guard->dual_right_done_ = true;
      guard->dual_success_ = guard->dual_success_ &&
        result.code == rclcpp_action::ResultCode::SUCCEEDED &&
        result.result && result.result->error_code == 0;
      if (guard->dual_left_done_) {
        if (guard->dual_success_) {
          guard->setStatusBilingual("双臂轨迹执行完成", "Dual-arm trajectory completed", false);
        } else {
          guard->setStatusBilingual("双臂轨迹执行失败", "Dual-arm trajectory failed", true);
        }
      }
      guard->right_goal_handle_.reset();
    };
    action_client_ = left_action_client_;
    active_action_client_ = left_action_client_;
    (void)left_action_client_->async_send_goal(left_goal, left_options);
    (void)right_action_client_->async_send_goal(right_goal, right_options);
    setStatusBilingual("已发送左右臂 Cartesian action", "Sent left & right Cartesian actions");
    return;
  }
  if (trajectory.points.empty()) {
    setStatusBilingual("轨迹没有点", "Trajectory has no waypoints", true);
    return;
  }
  if (!action_client_ || !action_client_->action_server_is_ready()) {
    setStatusBilingual("Cartesian action server 不在线", "Cartesian action server offline", true);
    return;
  }
  Action::Goal goal;
  double total_duration = 0.0;
  double max_linear_speed = 0.0;
  double max_angular_speed = 0.0;
  QString error;
  if (!buildGoal(trajectories_[row], goal, total_duration, max_linear_speed, max_angular_speed, error)) {
    setStatus(error, true);
    return;
  }
  QMessageBox confirmation(
    QMessageBox::Question,
    trUi("确认执行笛卡尔轨迹", "Confirm Cartesian Execution"),
    trUi(
      "即将执行轨迹“%1”。倍率 %2×，预计 %3 秒，最大直线速度 %4 mm/s，最大角速度 %5 deg/s。执行期间请勿同时使用 MoveIt 执行、JTC 轨迹、VR/IK 或其他控制源操作同一机械臂。确认执行吗？",
      "Execute trajectory \"%1\" (scale %2×, est. %3 s, max linear %4 mm/s, max angular %5 deg/s)? Do not send concurrent MoveIt/JTC/VR/IK commands.")
      .arg(trajectories_[row].name).arg(settings_.speed_scale, 0, 'f', 2)
      .arg(total_duration, 0, 'f', 2).arg(max_linear_speed, 0, 'f', 1)
      .arg(max_angular_speed, 0, 'f', 1),
    QMessageBox::Yes | QMessageBox::No, this);
  confirmation.setDefaultButton(QMessageBox::Yes);
  confirmation.setEscapeButton(QMessageBox::No);
  if (confirmation.exec() != QMessageBox::Yes) {
    setStatusBilingual("已取消执行", "Execution canceled");
    return;
  }
  QPointer<CartesianTrajectoryPanel> guard(this);
  rclcpp_action::Client<Action>::SendGoalOptions options;
  options.feedback_callback = [guard](GoalHandle::SharedPtr,
      const std::shared_ptr<const Action::Feedback> feedback) {
      if (!guard || !feedback) return;
      guard->setStatusBilingual(
        QString("执行中：%1/%2 位置误差 %3 mm 姿态误差 %4 deg")
          .arg(feedback->current_point).arg(feedback->total_points)
          .arg(feedback->position_error * 1000.0, 0, 'f', 2)
          .arg(feedback->orientation_error * 180.0 / M_PI, 0, 'f', 2),
        QString("Executing: %1/%2 pos err %3 mm rot err %4 deg")
          .arg(feedback->current_point).arg(feedback->total_points)
          .arg(feedback->position_error * 1000.0, 0, 'f', 2)
          .arg(feedback->orientation_error * 180.0 / M_PI, 0, 'f', 2));
    };
  options.goal_response_callback = [guard](GoalHandle::SharedPtr handle) {
      if (!guard) return;
      guard->goal_handle_ = handle;
      if (!handle) {
        guard->setStatusBilingual("Cartesian action goal 被拒绝", "Cartesian action goal rejected", true);
      }
    };
  options.result_callback = [guard](const GoalHandle::WrappedResult & result) {
      if (!guard) return;
      guard->goal_handle_.reset();
      if (result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result && result.result->error_code == 0) {
        guard->setStatusBilingual("轨迹执行完成", "Trajectory completed");
      } else if (result.code == rclcpp_action::ResultCode::CANCELED) {
        guard->setStatusBilingual("轨迹已取消", "Trajectory canceled");
      } else {
        const QString msg = result.result ? QString::fromStdString(result.result->message) : guard->trUi("无返回结果", "No result");
        guard->setStatusBilingual("轨迹执行失败：" + msg, "Trajectory failed: " + msg, true);
      }
    };
  active_action_client_ = action_client_;
  (void)action_client_->async_send_goal(goal, options);
  setStatusBilingual("已发送 Cartesian action", "Sent Cartesian action");
}

bool CartesianTrajectoryPanel::buildCartesianPathRequest(
  const Trajectory & trajectory, CartesianPath::Request & request,
  double & total_duration, QString & error) const
{
  if (trajectory.points.empty()) {
    error = trUi("轨迹没有点", "Trajectory has no waypoints");
    return false;
  }
  if (latest_joint_state_.name.empty() ||
    std::chrono::steady_clock::now() - latest_joint_state_time_ > std::chrono::seconds(1))
  {
    error = trUi("joint_states 不存在或反馈超过 1 秒", "joint_states missing or stale (> 1 s)");
    return false;
  }
  geometry_msgs::msg::Pose previous;
  if (!actualPose(previous)) {
    error = trUi("无法读取当前工具 TF，不能生成规划起点", "Cannot read current tool TF for planning start");
    return false;
  }
  request.header.frame_id = selectedBaseFrame().toStdString();
  request.start_state.joint_state = latest_joint_state_;
  request.start_state.is_diff = false;
  request.group_name = selectedArm().toStdString() + "_arm";
  request.link_name = selectedToolFrame().toStdString();
  request.max_step = 0.005;
  request.jump_threshold = 0.0;
  request.avoid_collisions = true;
  const double planning_scale = std::min(1.0, settings_.speed_scale);
  request.max_velocity_scaling_factor = planning_scale;
  request.max_acceleration_scaling_factor = planning_scale;
  total_duration = 0.0;
  for (std::size_t index = 0; index < trajectory.points.size(); ++index) {
    const auto & point = trajectory.points[index];
    if (!validPose(point.pose) || !validSpeed(point.linear_speed_mm_s, point.angular_speed_deg_s)) {
      error = trUi("第 %1 个点的位姿或速度无效", "Waypoint %1 pose or speed is invalid").arg(index + 1);
      return false;
    }
    const double effective_linear = point.linear_speed_mm_s * settings_.speed_scale;
    const double effective_angular = point.angular_speed_deg_s * settings_.speed_scale;
    if (effective_linear > kCommandMaxLinearSpeedMmS + 1e-9 ||
      effective_angular > kCommandMaxAngularSpeedDegS + 1e-9)
    {
      error = trUi("第 %1 个点的有效速度超过命令上限", "Waypoint %1 effective speed exceeds command limit").arg(index + 1);
      return false;
    }
    request.waypoints.push_back(point.pose);
    total_duration += segmentDuration(previous, point.pose,
      point.linear_speed_mm_s, point.angular_speed_deg_s, settings_.speed_scale);
    previous = point.pose;
  }
  return true;
}

void CartesianTrajectoryPanel::planTrajectory()
{
  if (planning_in_flight_) {
    return;
  }
  if (arm_selector_->currentData().toString() == "dual") {
    setStatusBilingual(
      "双臂同步模式暂不支持单组 MoveIt 笛卡尔路径预览，请使用直接执行",
      "Dual-arm sync does not support MoveIt preview; use Direct Execute", true);
    return;
  }
  if (!storeTable()) return;
  const int row = loaded_trajectory_index_;
  if (row < 0 || row >= static_cast<int>(trajectories_.size())) {
    setStatusBilingual("没有选中的轨迹", "No trajectory selected", true);
    return;
  }
  if (!cartesian_path_client_ || !cartesian_path_client_->service_is_ready()) {
    setStatusBilingual(
      "MoveIt compute_cartesian_path 服务未在线",
      "MoveIt compute_cartesian_path service offline", true);
    return;
  }
  CartesianPath::Request request;
  double requested_duration = 0.0;
  QString error;
  if (!buildCartesianPathRequest(trajectories_[row], request, requested_duration, error)) {
    setStatus(error, true);
    return;
  }
  invalidatePreview();
  planned_start_state_ = request.start_state;
  const uint64_t generation = ++plan_generation_;
  planning_in_flight_ = true;
  updatePlanButtonState();
  if (plan_timeout_timer_) {
    plan_timeout_timer_->start();
  }
  setStatusBilingual(
    QString("正在规划 Cartesian 路径，预计时长 %1 秒...").arg(requested_duration, 0, 'f', 2),
    QString("Planning Cartesian path, est. %1 s...").arg(requested_duration, 0, 'f', 2));
  auto request_ptr = std::make_shared<CartesianPath::Request>(request);
  QPointer<CartesianTrajectoryPanel> guard(this);
  cartesian_path_client_->async_send_request(request_ptr,
    [guard, generation](rclcpp::Client<CartesianPath>::SharedFuture future) {
      if (!guard || !guard->planning_in_flight_ || guard->plan_generation_ != generation) {
        return;
      }
      if (guard->plan_timeout_timer_) {
        guard->plan_timeout_timer_->stop();
      }
      guard->planning_in_flight_ = false;
      guard->updatePlanButtonState();
      const auto response = future.get();
      if (!response || response->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS ||
        response->fraction < 0.999 || response->solution.joint_trajectory.points.size() < 2)
      {
        const int code = response ? response->error_code.val : -1;
        const double fraction = response ? response->fraction : 0.0;
        guard->setStatusBilingual(
          QString("仿真规划失败：fraction=%1，MoveIt error=%2").arg(fraction, 0, 'f', 3).arg(code),
          QString("Planning failed: fraction=%1, MoveIt error=%2").arg(fraction, 0, 'f', 3).arg(code),
          true);
        return;
      }
      guard->planned_joint_trajectory_ = response->solution.joint_trajectory;
      guard->preview_valid_ = true;
      guard->publishPreview();
      guard->planned_execute_button_->setEnabled(true);
      guard->setStatusBilingual(
        QString("仿真规划成功：路径完成率 %1，轨迹点 %2，可执行已规划轨迹")
          .arg(response->fraction, 0, 'f', 3)
          .arg(static_cast<int>(guard->planned_joint_trajectory_.points.size())),
        QString("Planned OK: fraction %1, %2 points; ready to execute")
          .arg(response->fraction, 0, 'f', 3)
          .arg(static_cast<int>(guard->planned_joint_trajectory_.points.size())));
    });
}

void CartesianTrajectoryPanel::publishPreview()
{
  if (!display_trajectory_publisher_ || planned_joint_trajectory_.points.empty()) return;
  moveit_msgs::msg::DisplayTrajectory display;
  display.model_id = "openarmx";
  moveit_msgs::msg::RobotTrajectory trajectory;
  trajectory.joint_trajectory = planned_joint_trajectory_;
  display.trajectory.push_back(trajectory);
  display.trajectory_start = planned_start_state_;
  display_trajectory_publisher_->publish(display);
}

void CartesianTrajectoryPanel::executePlannedTrajectory()
{
  if (!preview_valid_ || planned_joint_trajectory_.points.empty()) {
    setStatusBilingual(
      "没有有效的仿真规划结果，请先生成仿真轨迹",
      "No valid planned trajectory; click Plan Preview first", true);
    return;
  }
  if (!joint_action_client_ || !joint_action_client_->action_server_is_ready()) {
    setStatusBilingual(
      "FollowJointTrajectory action server 不在线",
      "FollowJointTrajectory action server offline", true);
    return;
  }
  if (std::chrono::steady_clock::now() - latest_joint_state_time_ > std::chrono::seconds(1)) {
    invalidatePreview();
    setStatusBilingual(
      "当前 joint_states 已过期，请重新生成仿真轨迹",
      "Current joint_states stale; please re-plan preview", true);
    return;
  }
  for (std::size_t index = 0; index < planned_start_state_.joint_state.name.size(); ++index) {
    const auto & name = planned_start_state_.joint_state.name[index];
    const auto current = std::find(latest_joint_state_.name.begin(), latest_joint_state_.name.end(), name);
    if (current == latest_joint_state_.name.end()) {
      invalidatePreview();
      setStatusBilingual(
        "当前关节状态与规划起点不完整，请重新规划",
        "Incomplete joint state vs. planned start; please re-plan", true);
      return;
    }
    const auto current_index = static_cast<std::size_t>(
      std::distance(latest_joint_state_.name.begin(), current));
    if (index >= planned_start_state_.joint_state.position.size() ||
      current_index >= latest_joint_state_.position.size() ||
      std::abs(latest_joint_state_.position[current_index] -
      planned_start_state_.joint_state.position[index]) > 0.02)
    {
      invalidatePreview();
      setStatusBilingual(
        "机器人已偏离规划起点超过 0.02 rad，请重新规划",
        "Robot drifted > 0.02 rad from planned start; please re-plan", true);
      return;
    }
  }
  QMessageBox confirmation(
    QMessageBox::Question,
    trUi("确认执行已规划轨迹", "Confirm Planned Execution"),
    trUi("即将执行刚才通过 MoveIt 规划和碰撞检查的 JointTrajectory。确认执行吗？",
         "Execute the collision-checked MoveIt JointTrajectory?"),
    QMessageBox::Yes | QMessageBox::No, this);
  if (confirmation.exec() != QMessageBox::Yes) return;
  JointAction::Goal goal;
  goal.trajectory = planned_joint_trajectory_;
  QPointer<CartesianTrajectoryPanel> guard(this);
  rclcpp_action::Client<JointAction>::SendGoalOptions options;
  options.goal_response_callback = [guard](JointGoalHandle::SharedPtr handle) {
    if (!guard) return;
    guard->planned_goal_handle_ = handle;
    if (!handle) {
      guard->setStatusBilingual(
        "已规划 JointTrajectory 被控制器拒绝",
        "Planned JointTrajectory rejected by controller", true);
    }
  };
  options.result_callback = [guard](const JointGoalHandle::WrappedResult & result) {
    if (!guard) return;
    guard->planned_goal_handle_.reset();
    if (result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result &&
      result.result->error_code == control_msgs::action::FollowJointTrajectory::Result::SUCCESSFUL)
    {
      guard->setStatusBilingual("已规划轨迹执行完成", "Planned trajectory completed");
    } else if (result.code == rclcpp_action::ResultCode::CANCELED) {
      guard->setStatusBilingual("已规划轨迹已取消", "Planned trajectory canceled");
    } else {
      const QString reason = (result.result && !result.result->error_string.empty())
        ? QString::fromStdString(result.result->error_string)
        : QString("action result code=%1").arg(static_cast<int>(result.code));
      guard->setStatusBilingual(
        "已规划轨迹执行失败：" + reason,
        "Planned trajectory failed: " + reason, true);
    }
  };
  planned_action_client_ = joint_action_client_;
  (void)joint_action_client_->async_send_goal(goal, options);
  setStatusBilingual("正在执行已规划 JointTrajectory", "Executing planned JointTrajectory");
}

void CartesianTrajectoryPanel::clearPreview()
{
  invalidatePreview();
  if (display_trajectory_publisher_) {
    display_trajectory_publisher_->publish(moveit_msgs::msg::DisplayTrajectory{});
  }
  setStatusBilingual("已清除仿真轨迹预览", "Cleared preview trajectory");
}

void CartesianTrajectoryPanel::invalidatePreview()
{
  preview_valid_ = false;
  planned_joint_trajectory_.points.clear();
  planned_start_state_ = moveit_msgs::msg::RobotState{};
  if (planned_execute_button_) planned_execute_button_->setEnabled(false);
}

void CartesianTrajectoryPanel::cancelTrajectory()
{
  bool canceled = false;
  if (goal_handle_) {
    const auto client = active_action_client_
      ? active_action_client_
      : (action_client_ ? action_client_ : left_action_client_);
    if (client) {
      (void)client->async_cancel_goal(goal_handle_);
      canceled = true;
    }
  }
  if (right_goal_handle_ && right_action_client_) {
    (void)right_action_client_->async_cancel_goal(right_goal_handle_);
    canceled = true;
  }
  if (planned_goal_handle_) {
    const auto client = planned_action_client_ ? planned_action_client_ : joint_action_client_;
    if (client) {
      (void)client->async_cancel_goal(planned_goal_handle_);
      setStatusBilingual("正在取消已规划轨迹", "Canceling planned trajectory");
      return;
    }
  }
  if (canceled) {
    setStatusBilingual("正在取消轨迹", "Canceling trajectory");
  } else {
    setStatusBilingual("当前没有活动轨迹", "No active trajectory");
  }
}

bool CartesianTrajectoryPanel::validSpeed(double linear_speed_mm_s, double angular_speed_deg_s)
{
  return std::isfinite(linear_speed_mm_s) && std::isfinite(angular_speed_deg_s) &&
    linear_speed_mm_s >= kMinLinearSpeedMmS && linear_speed_mm_s <= kMaxLinearSpeedMmS &&
    angular_speed_deg_s >= kMinAngularSpeedDegS && angular_speed_deg_s <= kMaxAngularSpeedDegS;
}

bool CartesianTrajectoryPanel::validPose(const geometry_msgs::msg::Pose & pose)
{
  const auto & q = pose.orientation;
  const double norm = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
  return std::isfinite(pose.position.x) && std::isfinite(pose.position.y) &&
    std::isfinite(pose.position.z) && std::isfinite(norm) && norm > 1e-9;
}

double CartesianTrajectoryPanel::segmentDuration(
  const geometry_msgs::msg::Pose & from, const geometry_msgs::msg::Pose & to,
  double linear_speed_mm_s, double angular_speed_deg_s, double speed_scale)
{
  const double effective_linear_speed = linear_speed_mm_s * speed_scale;
  const double effective_angular_speed = angular_speed_deg_s * speed_scale;
  return std::max({
    kPeakSpeedRatio * pose_distance_mm(from, to) / effective_linear_speed,
    kPeakSpeedRatio * pose_angle_deg(from, to) / effective_angular_speed,
    kMinSegmentDuration});
}

void CartesianTrajectoryPanel::refreshTimingDisplay()
{
  if (!point_table_) return;
  if (arm_selector_ && arm_selector_->currentData().toString() == "dual") {
    geometry_msgs::msg::Pose left_previous;
    geometry_msgs::msg::Pose right_previous;
    bool have_left = actualPoseFor(base_frame_selector_->currentText(), tool_frame_selector_->currentText(), left_previous);
    bool have_right = actualPoseFor(right_base_frame_selector_->currentText(), right_tool_frame_selector_->currentText(), right_previous);
    storing_table_ = true;
    for (int row = 0; row < point_table_->rowCount(); ++row) {
      Point left;
      Point right;
      QString error;
      if (!readPoseRowAt(point_table_, row, kDualLeftOffset, left, error) ||
        !readPoseRowAt(point_table_, row, kDualRightOffset, right, error)) {
        continue;
      }
      double duration = 0.0;
      if (have_left && left.enabled) {
        duration = std::max(duration, segmentDuration(left_previous, left.pose,
          left.linear_speed_mm_s, left.angular_speed_deg_s, settings_.speed_scale));
        left_previous = left.pose;
        have_left = true;
      }
      if (have_right && right.enabled) {
        duration = std::max(duration, segmentDuration(right_previous, right.pose,
          right.linear_speed_mm_s, right.angular_speed_deg_s, settings_.speed_scale));
        right_previous = right.pose;
        have_right = true;
      }
      auto * item = point_table_->item(row, kDualDuration);
      if (!item) {
        item = new QTableWidgetItem;
        item->setFlags(item->flags() & ~Qt::ItemIsEditable);
        point_table_->setItem(row, kDualDuration, item);
      }
      item->setText(duration > 0.0 ? QString::number(duration, 'f', 2) : "—");
    }
    storing_table_ = false;
    return;
  }
  geometry_msgs::msg::Pose previous;
  bool have_previous = actualPose(previous);
  storing_table_ = true;
  for (int row = 0; row < point_table_->rowCount(); ++row) {
    Point point;
    QString error;
    if (!readPoseRow(point_table_, row, point, error)) continue;
    auto * item = point_table_->item(row, kColDuration);
    if (!item) {
      item = new QTableWidgetItem;
      item->setFlags(item->flags() & ~Qt::ItemIsEditable);
      point_table_->setItem(row, kColDuration, item);
    }
    if (!have_previous) {
      item->setText("—");
    } else {
      item->setText(QString::number(segmentDuration(previous, point.pose,
        point.linear_speed_mm_s, point.angular_speed_deg_s, settings_.speed_scale), 'f', 2));
    }
    previous = point.pose;
    have_previous = true;
  }
  storing_table_ = false;
}

bool CartesianTrajectoryPanel::buildGoal(
  const Trajectory & trajectory, Action::Goal & goal, double & total_duration,
  double & max_linear_speed, double & max_angular_speed, QString & error) const
{
  return buildGoalFor(selectedArm(), selectedBaseFrame(), selectedToolFrame(), trajectory.points,
    goal, total_duration, max_linear_speed, max_angular_speed, error);
}

bool CartesianTrajectoryPanel::buildGoalFor(
  const QString & arm, const QString & base, const QString & tool,
  const std::vector<Point> & points, Action::Goal & goal, double & total_duration,
  double & max_linear_speed, double & max_angular_speed, QString & error) const
{
  if (points.empty() || std::none_of(points.begin(), points.end(), [](const Point & point) {
      return point.enabled;
    })) {
    error = trUi("轨迹没有有效点", "Trajectory has no valid waypoints");
    return false;
  }
  geometry_msgs::msg::Pose previous;
  if (!actualPoseFor(base, tool, previous)) {
    error = trUi("无法读取执行时的当前工具 TF", "Cannot resolve current tool TF for execution");
    return false;
  }
  goal.arm = arm.toStdString();
  goal.base_frame = base.toStdString();
  goal.tool_frame = tool.toStdString();
  goal.trajectory.header.frame_id = goal.base_frame;
  double cumulative_duration = 0.0;
  for (std::size_t index = 0; index < points.size(); ++index) {
    const auto & point = points[index];
    if (!point.enabled) {
      continue;
    }
    if (!validPose(point.pose) || !validSpeed(point.linear_speed_mm_s, point.angular_speed_deg_s)) {
      error = trUi("点 %1 的位姿或速度无效", "Waypoint %1 pose or speed is invalid").arg(index + 1);
      return false;
    }
    const double effective_linear = point.linear_speed_mm_s * settings_.speed_scale;
    const double effective_angular = point.angular_speed_deg_s * settings_.speed_scale;
    if (effective_linear > kCommandMaxLinearSpeedMmS + 1e-9) {
      error = trUi(
        "点 %1 的有效直线速度 %2 mm/s 超过上限 %3 mm/s",
        "Waypoint %1 linear speed %2 mm/s exceeds limit %3 mm/s")
        .arg(index + 1).arg(effective_linear, 0, 'f', 1)
        .arg(kCommandMaxLinearSpeedMmS, 0, 'f', 1);
      return false;
    }
    if (effective_angular > kCommandMaxAngularSpeedDegS + 1e-9) {
      error = trUi(
        "点 %1 的有效角速度 %2 deg/s 超过上限 %3 deg/s",
        "Waypoint %1 angular speed %2 deg/s exceeds limit %3 deg/s")
        .arg(index + 1).arg(effective_angular, 0, 'f', 1)
        .arg(kCommandMaxAngularSpeedDegS, 0, 'f', 1);
      return false;
    }
    const double duration = segmentDuration(previous, point.pose,
      point.linear_speed_mm_s, point.angular_speed_deg_s, settings_.speed_scale);
    cumulative_duration += duration;
    max_linear_speed = std::max(max_linear_speed, effective_linear);
    max_angular_speed = std::max(max_angular_speed, effective_angular);

    trajectory_msgs::msg::MultiDOFJointTrajectoryPoint output;
    geometry_msgs::msg::Transform transform;
    transform.translation.x = point.pose.position.x;
    transform.translation.y = point.pose.position.y;
    transform.translation.z = point.pose.position.z;
    transform.rotation = point.pose.orientation;
    output.transforms.push_back(transform);
    const auto whole_seconds = static_cast<int32_t>(std::floor(cumulative_duration));
    output.time_from_start.sec = whole_seconds;
    output.time_from_start.nanosec = static_cast<uint32_t>(
      std::llround((cumulative_duration - whole_seconds) * 1e9));
    if (output.time_from_start.nanosec >= 1000000000u) {
      ++output.time_from_start.sec;
      output.time_from_start.nanosec -= 1000000000u;
    }
    goal.trajectory.points.push_back(output);
    previous = point.pose;
  }
  total_duration = cumulative_duration;
  return true;
}

void CartesianTrajectoryPanel::speedScaleChanged(double value)
{
  settings_.speed_scale = std::clamp(value, kMinSpeedScale, kMaxSpeedScale);
  speed_scale_slider_->blockSignals(true);
  speed_scale_slider_->setValue(static_cast<int>(std::lround(settings_.speed_scale * 100.0)));
  speed_scale_slider_->blockSignals(false);
  speed_scale_spin_->blockSignals(true);
  speed_scale_spin_->setValue(settings_.speed_scale);
  speed_scale_spin_->blockSignals(false);
  updateSpeedSummary();
  refreshTimingDisplay();
  invalidatePreview();
}

void CartesianTrajectoryPanel::speedScaleSliderChanged(int value)
{
  speedScaleChanged(static_cast<double>(value) / 100.0);
}

void CartesianTrajectoryPanel::updateSpeedSummary()
{
  if (!speed_summary_label_) return;
  speed_summary_label_->setText(
    trUi("默认速度 %1 mm/s，%2 deg/s。命令上限 %3 mm/s，%4 deg/s",
         "Default speed: %1 mm/s, %2 deg/s. Limit: %3 mm/s, %4 deg/s")
      .arg(settings_.default_linear_speed_mm_s, 0, 'f', 1)
      .arg(settings_.default_angular_speed_deg_s, 0, 'f', 1)
      .arg(kCommandMaxLinearSpeedMmS, 0, 'f', 1)
      .arg(kCommandMaxAngularSpeedDegS, 0, 'f', 1));
}

void CartesianTrajectoryPanel::openSettings()
{
  QDialog dialog(this);
  dialog.setWindowTitle(trUi("Cartesian 轨迹速度设置", "Cartesian Trajectory Speed Settings"));
  auto * form = new QFormLayout(&dialog);
  auto * linear = new QDoubleSpinBox(&dialog);
  linear->setRange(kMinLinearSpeedMmS, kMaxLinearSpeedMmS);
  linear->setDecimals(1);
  linear->setSuffix(" mm/s");
  linear->setValue(settings_.default_linear_speed_mm_s);
  auto * angular = new QDoubleSpinBox(&dialog);
  angular->setRange(kMinAngularSpeedDegS, kMaxAngularSpeedDegS);
  angular->setDecimals(1);
  angular->setSuffix(" deg/s");
  angular->setValue(settings_.default_angular_speed_deg_s);
  auto * scale = new QDoubleSpinBox(&dialog);
  scale->setRange(kMinSpeedScale, kMaxSpeedScale);
  scale->setDecimals(2);
  scale->setSingleStep(0.01);
  scale->setSuffix("×");
  scale->setValue(settings_.speed_scale);
  form->addRow(trUi("默认直线速度", "Default Linear Speed"), linear);
  form->addRow(trUi("默认角速度", "Default Angular Speed"), angular);
  form->addRow(trUi("默认执行倍率", "Default Speed Scale"), scale);
  auto * defaults = new QPushButton(trUi("恢复默认值", "Restore Defaults"), &dialog);
  form->addRow(defaults);
  auto * buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
  if (auto * ok_btn = buttons->button(QDialogButtonBox::Ok)) ok_btn->setText(trUi("确定", "OK"));
  if (auto * cancel_btn = buttons->button(QDialogButtonBox::Cancel)) cancel_btn->setText(trUi("取消", "Cancel"));
  form->addRow(buttons);
  connect(defaults, &QPushButton::clicked, [&]() {
    linear->setValue(kDefaultLinearSpeedMmS);
    angular->setValue(kDefaultAngularSpeedDegS);
    scale->setValue(kDefaultSpeedScale);
  });
  connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
  if (dialog.exec() != QDialog::Accepted) return;

  const Settings previous = settings_;
  settings_.default_linear_speed_mm_s = linear->value();
  settings_.default_angular_speed_deg_s = angular->value();
  settings_.speed_scale = scale->value();
  if (!saveSettings()) {
    settings_ = previous;
    setStatusBilingual("设置写入失败，保留原设置", "Failed to save settings; previous values kept", true);
    return;
  }
  speedScaleChanged(settings_.speed_scale);
  updateSpeedSummary();
  setStatusBilingual(
    "速度设置已保存，新默认值用于之后添加的点",
    "Speed settings saved; new defaults apply to newly added waypoints");
}

QString CartesianTrajectoryPanel::configDirectory()
{
  const QString root = QStandardPaths::writableLocation(QStandardPaths::ConfigLocation);
  return QDir(root).filePath("openarmx/cartesian_trajectory_panel");
}

QString CartesianTrajectoryPanel::settingsPath()
{
  return QDir(configDirectory()).filePath("settings.json");
}

QString CartesianTrajectoryPanel::libraryPath()
{
  return QDir(configDirectory()).filePath("trajectory_library.json");
}

void CartesianTrajectoryPanel::loadPersistentData()
{
  loadSettings();
  loadTrajectoryLibrary();
  speed_scale_slider_->setValue(static_cast<int>(std::lround(settings_.speed_scale * 100.0)));
  speed_scale_spin_->setValue(settings_.speed_scale);
}

void CartesianTrajectoryPanel::loadSettings()
{
  QFile file(settingsPath());
  if (!file.exists()) return;
  if (!file.open(QIODevice::ReadOnly)) {
    setStatus("速度设置文件无法读取", true);
    return;
  }
  QJsonParseError parse_error;
  const auto document = QJsonDocument::fromJson(file.readAll(), &parse_error);
  if (parse_error.error != QJsonParseError::NoError || !document.isObject()) {
    setStatus("速度设置文件格式无效，使用默认值", true);
    return;
  }
  const auto object = document.object();
  if (object.value("format").toString() != "openarmx_cartesian_trajectory_panel_settings" ||
    object.value("version").toInt() != 1)
  {
    setStatus("速度设置文件版本不支持，使用默认值", true);
    return;
  }
  double value = 0.0;
  if (json_number(object.value("default_linear_speed_mm_s"), value) &&
    value >= kMinLinearSpeedMmS && value <= kMaxLinearSpeedMmS)
  {
    settings_.default_linear_speed_mm_s = value;
  }
  if (json_number(object.value("default_angular_speed_deg_s"), value) &&
    value >= kMinAngularSpeedDegS && value <= kMaxAngularSpeedDegS)
  {
    settings_.default_angular_speed_deg_s = value;
  }
  if (json_number(object.value("speed_scale"), value) &&
    value >= kMinSpeedScale && value <= kMaxSpeedScale)
  {
    settings_.speed_scale = value;
  }
}

bool CartesianTrajectoryPanel::saveSettings() const
{
  if (!QDir().mkpath(configDirectory())) return false;
  QSaveFile file(settingsPath());
  if (!file.open(QIODevice::WriteOnly)) return false;
  const QJsonObject object{
    {"format", "openarmx_cartesian_trajectory_panel_settings"},
    {"version", 1},
    {"default_linear_speed_mm_s", settings_.default_linear_speed_mm_s},
    {"default_angular_speed_deg_s", settings_.default_angular_speed_deg_s},
    {"speed_scale", settings_.speed_scale}};
  if (file.write(QJsonDocument(object).toJson(QJsonDocument::Indented)) < 0) return false;
  return file.commit();
}

void CartesianTrajectoryPanel::markChanged()
{
  if (!saveTrajectoryLibrary()) {
    setStatus("轨迹库写入失败", true);
  }
  refreshTimingDisplay();
}

void CartesianTrajectoryPanel::loadTrajectoryLibrary()
{
  QFile file(libraryPath());
  if (!file.exists()) return;
  std::vector<Trajectory> loaded;
  QString error;
  if (!readTrajectoryFile(libraryPath(), loaded, error)) {
    setStatus("轨迹库加载失败：" + error, true);
    return;
  }
  trajectories_ = std::move(loaded);
}

bool CartesianTrajectoryPanel::writeTrajectoryFile(
  const QString & path, const std::vector<Trajectory> & trajectories) const
{
  const QFileInfo info(path);
  if (!QDir().mkpath(info.absolutePath())) return false;
  QSaveFile file(path);
  if (!file.open(QIODevice::WriteOnly)) return false;
  QJsonArray trajectory_array;
  for (const auto & trajectory : trajectories) {
    QJsonArray points;
    for (const auto & point : trajectory.points) {
      points.append(pose_point_json(point.name, point.pose,
        point.linear_speed_mm_s, point.angular_speed_deg_s, point.enabled));
    }
    QJsonObject object{
      {"name", trajectory.name}, {"mode", trajectory.mode}, {"arm", trajectory.arm},
      {"base_frame", trajectory.base_frame}, {"tool_frame", trajectory.tool_frame},
      {"left_base_frame", trajectory.left_base_frame}, {"left_tool_frame", trajectory.left_tool_frame},
      {"right_base_frame", trajectory.right_base_frame}, {"right_tool_frame", trajectory.right_tool_frame},
      {"points", points}};
    if (trajectory.mode == "dual") {
      QJsonArray left_points;
      QJsonArray right_points;
      for (const auto & point : trajectory.left_points) {
        left_points.append(pose_point_json(point.name, point.pose,
          point.linear_speed_mm_s, point.angular_speed_deg_s, point.enabled));
      }
      for (const auto & point : trajectory.right_points) {
        right_points.append(pose_point_json(point.name, point.pose,
          point.linear_speed_mm_s, point.angular_speed_deg_s, point.enabled));
      }
      object.insert("left_points", left_points);
      object.insert("right_points", right_points);
    }
    trajectory_array.append(object);
  }
  const QJsonObject root{
    {"format", "openarmx_cartesian_trajectory_library"},
    {"version", 2}, {"trajectories", trajectory_array}};
  if (file.write(QJsonDocument(root).toJson(QJsonDocument::Indented)) < 0) return false;
  return file.commit();
}

bool CartesianTrajectoryPanel::saveTrajectoryLibrary() const
{
  return writeTrajectoryFile(libraryPath(), trajectories_);
}

bool CartesianTrajectoryPanel::readTrajectoryFile(
  const QString & path, std::vector<Trajectory> & output, QString & error) const
{
  QFile file(path);
  if (!file.open(QIODevice::ReadOnly)) {
    error = "文件无法打开";
    return false;
  }
  QJsonParseError parse_error;
  const auto document = QJsonDocument::fromJson(file.readAll(), &parse_error);
  if (parse_error.error != QJsonParseError::NoError || !document.isObject()) {
    error = "JSON 格式无效";
    return false;
  }
  const auto root = document.object();
  const int version = root.value("version").toInt();
  if (root.value("format").toString() != "openarmx_cartesian_trajectory_library" ||
    (version != 1 && version != 2))
  {
    error = "轨迹文件版本不支持";
    return false;
  }
  const auto trajectory_values = root.value("trajectories").toArray();
  if (trajectory_values.isEmpty() || trajectory_values.size() > 1000) {
    error = "轨迹数量无效";
    return false;
  }
  std::vector<Trajectory> parsed;
  for (const auto & value : trajectory_values) {
    if (!value.isObject()) {
      error = "轨迹条目无效";
      return false;
    }
    const auto object = value.toObject();
    Trajectory trajectory;
    trajectory.name = object.value("name").toString().trimmed();
    trajectory.mode = object.value("mode").toString();
    trajectory.arm = object.value("arm").toString();
    trajectory.base_frame = object.value("base_frame").toString().trimmed();
    trajectory.tool_frame = object.value("tool_frame").toString().trimmed();
    if (trajectory.mode.isEmpty()) {
      trajectory.mode = (trajectory.arm == "right") ? "right" : "left";
    }
    if (trajectory.mode == "dual") {
      trajectory.left_base_frame = object.value("left_base_frame").toString().trimmed();
      trajectory.left_tool_frame = object.value("left_tool_frame").toString().trimmed();
      trajectory.right_base_frame = object.value("right_base_frame").toString().trimmed();
      trajectory.right_tool_frame = object.value("right_tool_frame").toString().trimmed();
    }
    if (trajectory.name.isEmpty() || trajectory.name.size() > 128 ||
      (trajectory.mode != "left" && trajectory.mode != "right" && trajectory.mode != "dual") ||
      (trajectory.mode != "dual" && (trajectory.arm != "left" && trajectory.arm != "right")) ||
      (trajectory.mode != "dual" && (trajectory.base_frame.isEmpty() || trajectory.tool_frame.isEmpty())) ||
      (trajectory.mode == "dual" && (trajectory.left_base_frame.isEmpty() || trajectory.left_tool_frame.isEmpty() ||
        trajectory.right_base_frame.isEmpty() || trajectory.right_tool_frame.isEmpty())) ||
      !object.value("points").isArray())
    {
      error = "轨迹元数据无效";
      return false;
    }
    const auto point_values = object.value("points").toArray();
    if (point_values.size() > 10000) {
      error = "轨迹点数量超过限制";
      return false;
    }
    auto parse_points = [this](const QJsonArray & values, std::vector<Point> & destination, QString & parse_error) {
      for (const auto & point_value : values) {
      if (!point_value.isObject()) {
        parse_error = "点位条目无效";
        return false;
      }
      const auto point_object = point_value.toObject();
      Point point;
      point.name = point_object.value("name").toString().trimmed();
      const auto position = point_object.value("position_m").toArray();
      const auto orientation = point_object.value("orientation_quaternion_xyzw").toArray();
      if (point.name.isEmpty() || point.name.size() > 128 || position.size() != 3 ||
        orientation.size() != 4)
      {
        parse_error = "点位字段不完整";
        return false;
      }
      double values[7];
      for (int index = 0; index < 3; ++index) {
        if (!json_number(position[index], values[index])) {
          parse_error = "位置数值无效";
          return false;
        }
      }
      for (int index = 0; index < 4; ++index) {
        if (!json_number(orientation[index], values[index + 3])) {
          parse_error = "四元数数值无效";
          return false;
        }
      }
      point.pose.position.x = values[0];
      point.pose.position.y = values[1];
      point.pose.position.z = values[2];
      point.pose.orientation.x = values[3];
      point.pose.orientation.y = values[4];
      point.pose.orientation.z = values[5];
      point.pose.orientation.w = values[6];
      point.enabled = point_object.contains("enabled") ? point_object.value("enabled").toBool() : true;
      if (!point.enabled) {
        destination.push_back(point);
        continue;
      }
      if (!json_number(point_object.value("linear_speed_mm_s"), point.linear_speed_mm_s) ||
        !json_number(point_object.value("angular_speed_deg_s"), point.angular_speed_deg_s) ||
        !validSpeed(point.linear_speed_mm_s, point.angular_speed_deg_s) || !validPose(point.pose))
      {
        parse_error = "点位速度或姿态超出范围";
        return false;
      }
      const double q_norm = std::sqrt(
        point.pose.orientation.x * point.pose.orientation.x +
        point.pose.orientation.y * point.pose.orientation.y +
        point.pose.orientation.z * point.pose.orientation.z +
        point.pose.orientation.w * point.pose.orientation.w);
      point.pose.orientation.x /= q_norm;
      point.pose.orientation.y /= q_norm;
      point.pose.orientation.z /= q_norm;
      point.pose.orientation.w /= q_norm;
      destination.push_back(point);
      }
      return true;
    };
    if (!parse_points(point_values, trajectory.points, error)) {
      return false;
    }
    if (trajectory.mode == "dual") {
      if (!parse_points(object.value("left_points").toArray(), trajectory.left_points, error) ||
        !parse_points(object.value("right_points").toArray(), trajectory.right_points, error) ||
        trajectory.left_points.size() != trajectory.right_points.size()) {
        error = "双臂轨迹左右点数量不一致";
        return false;
      }
    }
    parsed.push_back(std::move(trajectory));
  }
  output = std::move(parsed);
  return true;
}

void CartesianTrajectoryPanel::importTrajectories()
{
  if (!storeTable()) return;
  const QString path = QFileDialog::getOpenFileName(
    this, trUi("导入轨迹", "Import Trajectories"), QDir::homePath(),
    trUi("JSON 文件 (*.json)", "JSON Files (*.json)"));
  if (path.isEmpty()) return;
  std::vector<Trajectory> imported;
  QString error;
  if (!readTrajectoryFile(path, imported, error)) {
    setStatusBilingual("导入失败：" + error, "Import failed: " + error, true);
    return;
  }
  const bool has_name_conflict = std::any_of(imported.begin(), imported.end(), [this](
      const Trajectory & imported_trajectory) {
      return std::any_of(trajectories_.begin(), trajectories_.end(),
        [&imported_trajectory](const Trajectory & existing) {
          return existing.name == imported_trajectory.name;
        });
    });
  bool overwrite = false;
  if (has_name_conflict) {
    QMessageBox choice(
      QMessageBox::Question,
      trUi("导入同名轨迹", "Import Name Conflict"),
      trUi("导入文件包含当前轨迹库中已有的名称。请选择处理方式。",
           "Imported file contains names already in the library. Choose how to proceed."),
      QMessageBox::NoButton, this);
    auto * overwrite_button = choice.addButton(trUi("覆盖同名", "Overwrite"), QMessageBox::AcceptRole);
    auto * append_button = choice.addButton(trUi("追加并重命名", "Append & Rename"), QMessageBox::DestructiveRole);
    auto * cancel_button = choice.addButton(trUi("取消", "Cancel"), QMessageBox::RejectRole);
    choice.setDefaultButton(append_button);
    choice.exec();
    if (choice.clickedButton() == cancel_button) {
      return;
    }
    overwrite = choice.clickedButton() == overwrite_button;
  }
  const auto original = trajectories_;
  for (auto & trajectory : imported) {
    if (overwrite) {
      const auto existing = std::find_if(trajectories_.begin(), trajectories_.end(),
        [&trajectory](const Trajectory & item) { return item.name == trajectory.name; });
      if (existing != trajectories_.end()) {
        *existing = std::move(trajectory);
        continue;
      }
      trajectories_.push_back(std::move(trajectory));
      continue;
    }
    const QString base_name = trajectory.name;
    int suffix = 2;
    while (std::any_of(trajectories_.begin(), trajectories_.end(), [&](const Trajectory & item) {
      return item.name == trajectory.name;
    })) {
      trajectory.name = base_name + QString("_%1").arg(suffix++);
    }
    trajectories_.push_back(std::move(trajectory));
  }
  if (!saveTrajectoryLibrary()) {
    trajectories_ = original;
    setStatusBilingual("导入失败：轨迹库写入失败", "Import failed: unable to write library", true);
    return;
  }
  updateTrajectoryList();
  trajectory_list_->setCurrentRow(static_cast<int>(trajectories_.size()) - 1);
  setStatusBilingual(
    QString("已导入 %1 条轨迹").arg(imported.size()),
    QString("Imported %1 trajectory(ies)").arg(imported.size()));
}

void CartesianTrajectoryPanel::exportTrajectories()
{
  if (!storeTable()) return;
  const int row = loaded_trajectory_index_;
  if (row < 0 || row >= static_cast<int>(trajectories_.size())) return;
  bool accepted = false;
  const QString opt_current = trUi("当前轨迹", "Current Trajectory");
  const QString opt_all = trUi("全部轨迹", "All Trajectories");
  const QString selection = QInputDialog::getItem(
    this, trUi("导出轨迹", "Export Trajectories"), trUi("导出内容", "Export Scope"),
    {opt_current, opt_all}, 0, false, &accepted);
  if (!accepted) return;
  const bool export_all = (selection == opt_all);
  const std::vector<Trajectory> exported = export_all ? trajectories_ :
    std::vector<Trajectory>{trajectories_[row]};
  const QString default_name = export_all ? "cartesian_trajectories.json" :
    trajectories_[row].name + ".json";
  const QString path = QFileDialog::getSaveFileName(
    this, trUi("导出轨迹", "Export Trajectories"), QDir::homePath() + "/" + default_name,
    trUi("JSON 文件 (*.json)", "JSON Files (*.json)"));
  if (path.isEmpty()) return;
  if (!writeTrajectoryFile(path, exported)) {
    setStatusBilingual("导出失败", "Export failed", true);
    return;
  }
  setStatusBilingual(
    QString("已导出 %1 条轨迹：%2").arg(exported.size()).arg(path),
    QString("Exported %1 trajectory(ies): %2").arg(exported.size()).arg(path));
}

PLUGINLIB_EXPORT_CLASS(
  openarmx_cartesian_trajectory_panel::CartesianTrajectoryPanel, rviz_common::Panel)
}  // namespace openarmx_cartesian_trajectory_panel
