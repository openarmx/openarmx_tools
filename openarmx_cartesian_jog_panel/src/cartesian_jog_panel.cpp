#include "openarmx_cartesian_jog_panel/cartesian_jog_panel.hpp"

#include <openarmx_jog_interlock/cartesian_jog.hpp>
#include <pluginlib/class_list_macros.hpp>

#include <QCheckBox>
#include <QDialog>
#include <QEvent>
#include <QFormLayout>
#include <QFrame>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QPushButton>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QStringList>
#include <QToolButton>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <functional>

#include <rviz_common/display.hpp>
#include <rviz_common/display_group.hpp>
#include <rviz_common/properties/property.hpp>
#include <rviz_common/visualization_manager.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace openarmx_cartesian_jog_panel
{
using openarmx_jog_interlock::Channel;
using openarmx_jog_interlock::Source;
namespace cartesian = openarmx_jog_interlock::cartesian;

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr const char * kMarkerTopic = "/openarmx_cartesian_jog_panel/frame_markers";
constexpr const char * kControllerBaseFrame = "openarmx_body_link0";

constexpr const char * kPanelButtonQss =
  "QPushButton { padding: 4px 8px; border: 1px solid #cbd5e1; border-radius: 4px; "
  "background-color: #f8fafc; color: #1e293b; }"
  "QPushButton:hover { background-color: #e2e8f0; border-color: #94a3b8; }"
  "QPushButton:pressed { background-color: #cbd5e1; border-color: #64748b; }"
  "QPushButton:disabled { background-color: #e5e7eb; color: #9ca3af; border-color: #d1d5db; }";

constexpr const char * kJogActiveQss =
  "QPushButton { background-color: #dbeafe; color: #1d4ed8; border: 2px solid #2563eb; "
  "border-radius: 4px; font-weight: bold; padding: 4px 8px; }";

constexpr const char * kJogWarningQss =
  "QPushButton { background-color: #fef3c7; color: #92400e; border: 2px solid #f59e0b; "
  "border-radius: 4px; font-weight: bold; padding: 4px 8px; }";

void setTextIfChanged(QLabel * label, const QString & text)
{
  if (label && label->text() != text) {
    label->setText(text);
  }
}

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

class HoldButton : public QPushButton
{
public:
  using QPushButton::QPushButton;
  std::function<void()> on_leave;

protected:
  void leaveEvent(QEvent * event) override
  {
    if (isDown() && on_leave) {
      on_leave();
    }
    QPushButton::leaveEvent(event);
  }
};

visualization_msgs::msg::Marker makeMarker(
  const std::string & frame_id, const std::string & name, int id, int type,
  const rclcpp::Time & stamp)
{
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = frame_id;
  marker.header.stamp = stamp;
  marker.ns = name;
  marker.id = id;
  marker.type = type;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.lifetime.sec = 0;
  marker.lifetime.nanosec = 150000000;
  return marker;
}

std_msgs::msg::ColorRGBA axisColor(int axis)
{
  std_msgs::msg::ColorRGBA color;
  color.a = 1.0F;
  if (axis == 0) {
    color.r = 0.86F;
    color.g = 0.12F;
    color.b = 0.12F;
  } else if (axis == 1) {
    color.r = 0.12F;
    color.g = 0.72F;
    color.b = 0.20F;
  } else {
    color.r = 0.12F;
    color.g = 0.35F;
    color.b = 0.90F;
  }
  return color;
}
}  // namespace

CartesianJogPanel::CartesianJogPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  latest_tf_.setIdentity();
  desired_pose_.setIdentity();
  createLayout();
}

CartesianJogPanel::~CartesianJogPanel()
{
  stopMotion();
  if (ros_timer_) {
    ros_timer_->stop();
  }
  if (tf_executor_) {
    tf_executor_->cancel();
  }
  if (tf_thread_.joinable()) {
    tf_thread_.join();
  }
  if (rclcpp::ok() && marker_publisher_ && tf_node_) {
    visualization_msgs::msg::MarkerArray clear_array;
    auto clear = makeMarker(
      "", "openarmx_cartesian_jog", 0, visualization_msgs::msg::Marker::CUBE,
      tf_node_->get_clock()->now());
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    clear_array.markers.push_back(clear);
    marker_publisher_->publish(clear_array);
  }
  ros_jog_timer_.reset();
  marker_timer_.reset();
  current_pose_subs_[0].reset();
  current_pose_subs_[1].reset();
  channels_[0].reset();
  channels_[1].reset();
  marker_publisher_.reset();
  diagnostics_subscription_.reset();
  list_controllers_client_.reset();
  if (tf_executor_ && tf_node_ && rclcpp::ok()) {
    tf_executor_->remove_node(tf_node_);
  }
  if (executor_ && node_ && rclcpp::ok()) {
    executor_->remove_node(node_);
  }
  tf_listener_.reset();
  tf_buffer_.reset();
  tf_executor_.reset();
  tf_node_.reset();
  executor_.reset();
  node_.reset();
}

void CartesianJogPanel::onInitialize()
{
  node_ = std::make_shared<rclcpp::Node>("openarmx_cartesian_jog_panel_node");
  list_controllers_client_ = node_->create_client<controller_manager_msgs::srv::ListControllers>(
    "controller_manager/list_controllers");

  tf_node_ = std::make_shared<rclcpp::Node>("openarmx_cartesian_jog_panel_tf_node");
  const auto rt_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
  for (int i = 0; i < 2; ++i) {
    const std::string side = i == 0 ? "left" : "right";
    auto publisher = tf_node_->create_publisher<geometry_msgs::msg::PoseStamped>(
      side + "_cartesian_controller/target_pose", rt_qos);
    channels_[i] = std::make_unique<Channel>(*tf_node_, side, publisher);
    current_pose_subs_[i] = tf_node_->create_subscription<geometry_msgs::msg::PoseStamped>(
      side + "_cartesian_controller/current_pose", rclcpp::QoS(1).best_effort(),
      [this, i](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        onCurrentPose(i, msg);
      });
  }

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(tf_node_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, tf_node_, false);
  marker_publisher_ = tf_node_->create_publisher<visualization_msgs::msg::MarkerArray>(
    kMarkerTopic, rclcpp::QoS(5));
  marker_timer_ = tf_node_->create_wall_timer(
    std::chrono::milliseconds(33), [this]() { publishFrameMarkers(); });
  // Run real-time jog streaming at 200 Hz (5 ms) on the dedicated ROS executor thread
  // so Qt UI rendering stalls never trip the RT Cartesian controller command timeout.
  ros_jog_timer_ = tf_node_->create_wall_timer(
    std::chrono::milliseconds(5), [this]() { rosJogTick(); });
  tf_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  tf_executor_->add_node(tf_node_);
  tf_thread_ = std::thread([this]() {
    if (tf_executor_) {
      tf_executor_->spin();
    }
  });
  panel_visible_.store(isVisible());
  ensureMarkerDisplay();
  syncMarkerConfig();

  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);
  ros_timer_ = new QTimer(this);
  connect(ros_timer_, &QTimer::timeout, this, [this]() {
    if (!rclcpp::ok()) {
      return;
    }
    if (executor_) {
      executor_->spin_some();
    }
    if (!rclcpp::ok()) {
      return;
    }
    discoverCartesianController();
    updateTfDisplay();
  });
  ros_timer_->start(20);

  setStatus(trUi(
    "状态：等待 robot_state_publisher 与 250Hz 实时笛卡尔控制器",
    "Status: Waiting for robot_state_publisher and 250Hz RT Cartesian controller"));
}

void CartesianJogPanel::discoverCartesianController()
{
  if (!node_ || !rclcpp::ok()) {
    return;
  }
  if (list_controllers_future_.valid() &&
    list_controllers_future_.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready)
  {
    try {
      const auto resp = list_controllers_future_.get();
      controller_states_.clear();
      if (resp) {
        for (const auto & ctrl : resp->controller) {
          controller_states_[ctrl.name] = ctrl.state;
        }
        cm_state_valid_ = true;
      }
    } catch (const std::exception &) {
      cm_state_valid_ = false;
    }
    list_controllers_future_ = {};
  }

  const auto now = std::chrono::steady_clock::now();
  if (now < next_discovery_time_) {
    return;
  }
  next_discovery_time_ = now + std::chrono::milliseconds(300);

  if (list_controllers_client_ && !list_controllers_future_.valid()) {
    if (list_controllers_client_->service_is_ready()) {
      auto req = std::make_shared<controller_manager_msgs::srv::ListControllers::Request>();
      list_controllers_future_ = list_controllers_client_->async_send_request(req).future.share();
    } else {
      cm_state_valid_ = false;
      controller_states_.clear();
    }
  }

  const std::string my_ns = node_->get_namespace();
  const std::string prefix = (my_ns.empty() || my_ns == "/") ? "/" : (my_ns + "/");
  const auto graph_nodes = node_->get_node_names();
  auto node_online = [&](const std::string & name) {
    return std::find(graph_nodes.begin(), graph_nodes.end(), prefix + name) != graph_nodes.end();
  };

  auto eval_arm = [&](const std::string & side) -> BackendState {
    const std::string ctrl_name = side + "_cartesian_controller";
    const std::string mux_name = side + "_controller_mux";
    if (cm_state_valid_) {
      auto it = controller_states_.find(ctrl_name);
      if (it == controller_states_.end()) {
        return BackendState::Unavailable;
      }
      if (it->second == "active") {
        return BackendState::Active;
      }
      if (it->second == "inactive" && node_online(mux_name)) {
        return BackendState::StandbyMux;
      }
      return BackendState::Unavailable;
    }
    // Brief initial grace window before first ListControllers response arrives.
    if (node_online(ctrl_name)) {
      return node_online(mux_name) ? BackendState::StandbyMux : BackendState::Active;
    }
    return BackendState::Unavailable;
  };

  const std::string sel_arm = selectedArm();
  const std::string other_arm = (sel_arm == "left") ? "right" : "left";
  const std::string target_ctrl = sel_arm + "_cartesian_controller";
  const BackendState next_state = eval_arm(sel_arm);
  const bool next_other_avail = (eval_arm(other_arm) != BackendState::Unavailable);

  if (next_state == BackendState::Unavailable) {
    if (backend_state_ != BackendState::Unavailable || !active_controller_.empty() ||
        other_arm_available_ != next_other_avail)
    {
      other_arm_available_ = next_other_avail;
      bindCartesianController("", BackendState::Unavailable);
    }
    return;
  }

  other_arm_available_ = next_other_avail;
  if (active_controller_ != target_ctrl || backend_state_ != next_state) {
    bindCartesianController(target_ctrl, next_state);
  }
}

void CartesianJogPanel::bindCartesianController(
  const std::string & controller_name, BackendState state)
{
  const bool same_controller =
    !controller_name.empty() && controller_name == active_controller_ &&
    backend_state_ != BackendState::Unavailable && state != BackendState::Unavailable;

  // Preserve active jog sessions when the same controller seamlessly transitions
  // between StandbyMux (inactive) and Active inside 4-in-1 unified mode.
  if (!same_controller) {
    stopMotion();
    diagnostics_subscription_.reset();
    {
      std::lock_guard<std::mutex> lock(jog_mutex_);
      blocked_direction_valid_ = false;
      rt_blocked_ticks_ = 0;
    }
  }

  active_controller_ = controller_name;
  backend_state_ = state;

  if (active_controller_.empty() || backend_state_ == BackendState::Unavailable ||
      !node_ || !rclcpp::ok())
  {
    refreshConnectionStatusText();
    updateControlAvailability();
    return;
  }

  if (!same_controller) {
    diagnostics_subscription_ = node_->create_subscription<std_msgs::msg::Float64MultiArray>(
      active_controller_ + "/diagnostics", rclcpp::QoS(1).best_effort(),
      [this](std_msgs::msg::Float64MultiArray::SharedPtr message) { onDiagnostics(message); });
  }

  refreshConnectionStatusText();
  updateControlAvailability();
}

QString CartesianJogPanel::trUi(const char * zh, const char * en) const
{
  return english_ ? QString::fromUtf8(en) : QString::fromUtf8(zh);
}

void CartesianJogPanel::refreshConnectionStatusText()
{
  if (backend_state_ == BackendState::Unavailable || active_controller_.empty()) {
    const QString arm_name = (selectedArm() == "left") ? trUi("左臂", "Left arm") : trUi("右臂", "Right arm");
    const QString other_name = (selectedArm() == "left") ? trUi("右臂", "Right arm") : trUi("左臂", "Left arm");
    if (other_arm_available_) {
      setStatus(
        trUi("状态：%1笛卡尔实时控制器未加载（%2可用，请切换上方机械臂）",
             "Status: %1 RT Cartesian controller unavailable (%2 ready, switch arm above)")
          .arg(arm_name, other_name),
        true);
    } else {
      setStatus(trUi(
        "状态：等待 250Hz 实时笛卡尔控制器上线（请启动 Unified 或 Cartesian RT 控制栈）",
        "Status: Waiting for 250Hz RT Cartesian controller (launch Unified or Cartesian RT stack)"), true);
    }
    return;
  }

  const QString mode_tag = (backend_state_ == BackendState::StandbyMux)
    ? trUi("已就绪（四合一待命，点动自动切换）", "Ready (Unified Mux standby, auto-switch on jog)")
    : trUi("已连接 250Hz 实时笛卡尔控制器", "Connected to 250Hz RT Cartesian controller");
  setStatus(QString("%1 [%2] · %3 → %4")
    .arg(mode_tag,
         QString::fromStdString(active_controller_),
         QString::fromStdString(selectedBaseFrame()),
         QString::fromStdString(selectedToolFrame())));
}

void CartesianJogPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  int value = 0;
  QString left_tool;
  QString right_tool;
  QString text;
  if (config.mapGetInt("arm", &value) && arm_selector_) {
    arm_selector_->setCurrentIndex(std::clamp(value, 0, 1));
  }
  if (config.mapGetInt("linear_speed_tenth_mm_s", &value) && linear_speed_slider_) {
    linear_speed_slider_->setValue(
      std::clamp(value, linear_speed_slider_->minimum(), linear_speed_slider_->maximum()));
  }
  if (config.mapGetInt("angular_speed_tenth_deg_s", &value) && angular_speed_slider_) {
    angular_speed_slider_->setValue(
      std::clamp(value, angular_speed_slider_->minimum(), angular_speed_slider_->maximum()));
  }
  if (config.mapGetString("base_frame", &text) && base_frame_selector_ && !text.isEmpty()) {
    base_frame_selector_->setCurrentText(text);
  }
  if (config.mapGetString("left_tool_frame", &text) && !text.isEmpty()) {
    left_tool = text;
    if (tool_frame_selector_) {
      tool_frame_selector_->setProperty("left_saved_frame", text);
    }
  }
  if (config.mapGetString("right_tool_frame", &text) && !text.isEmpty()) {
    right_tool = text;
    if (tool_frame_selector_) {
      tool_frame_selector_->setProperty("right_saved_frame", text);
    }
  }
  if (tool_frame_selector_ && arm_selector_) {
    const QString saved = arm_selector_->currentIndex() == 0 ? left_tool : right_tool;
    if (!saved.isEmpty()) {
      tool_frame_selector_->setCurrentText(saved);
    }
  }
  config.mapGetBool("show_base_frame", &show_base_frame_);
  config.mapGetBool("show_tool_frame", &show_tool_frame_);
  config.mapGetBool("highlight_jog_reference", &highlight_reference_);
  config.mapGetBool("show_xyz_axis_labels", &show_axis_labels_);
  if (show_base_frame_check_) {
    show_base_frame_check_->setChecked(show_base_frame_);
  }
  if (show_tool_frame_check_) {
    show_tool_frame_check_->setChecked(show_tool_frame_);
  }
  if (highlight_reference_check_) {
    highlight_reference_check_->setChecked(highlight_reference_);
  }
  if (show_axis_labels_check_) {
    show_axis_labels_check_->setChecked(show_axis_labels_);
  }
  if (config.mapGetString("language", &text)) {
    english_ = (text.compare("en", Qt::CaseInsensitive) == 0);
    if (lang_button_) {
      QSignalBlocker blocker(lang_button_);
      lang_button_->setChecked(english_);
    }
    applyLanguage();
  }
  syncMarkerConfig();
}

void CartesianJogPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue("language", english_ ? "en" : "zh");
  config.mapSetValue("arm", arm_selector_ ? arm_selector_->currentIndex() : 0);
  config.mapSetValue("base_frame", QString::fromStdString(selectedBaseFrame()));
  config.mapSetValue("linear_speed_tenth_mm_s", linear_speed_tenth_mm_s_);
  config.mapSetValue("angular_speed_tenth_deg_s", angular_speed_tenth_deg_s_);
  const QString current_tool = QString::fromStdString(selectedToolFrame());
  const QString left_tool = arm_selector_ && arm_selector_->currentIndex() == 0 ? current_tool :
    (tool_frame_selector_ ? tool_frame_selector_->property("left_saved_frame").toString() : QString());
  const QString right_tool = arm_selector_ && arm_selector_->currentIndex() == 1 ? current_tool :
    (tool_frame_selector_ ? tool_frame_selector_->property("right_saved_frame").toString() : QString());
  config.mapSetValue("left_tool_frame", left_tool.isEmpty() ? QString("openarmx_left_link7_pico") : left_tool);
  config.mapSetValue("right_tool_frame", right_tool.isEmpty() ? QString("openarmx_right_link7_pico") : right_tool);
  config.mapSetValue("show_base_frame", show_base_frame_);
  config.mapSetValue("show_tool_frame", show_tool_frame_);
  config.mapSetValue("highlight_jog_reference", highlight_reference_);
  config.mapSetValue("show_xyz_axis_labels", show_axis_labels_);
}

void CartesianJogPanel::createLayout()
{
  setStyleSheet(QString::fromUtf8(kPanelButtonQss));

  auto * layout = new QVBoxLayout;
  layout->setContentsMargins(6, 6, 6, 6);
  layout->setSpacing(5);

  auto * title_row = new QHBoxLayout;
  title_row->setSpacing(4);
  title_label_ = new QLabel;
  title_label_->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);
  title_label_->setWordWrap(true);
  title_row->addWidget(title_label_, 1);

  lang_button_ = new QToolButton;
  lang_button_->setObjectName("lang_toggle_button");
  lang_button_->setText("CN/EN");
  lang_button_->setCheckable(true);
  lang_button_->setChecked(english_);
  lang_button_->setFixedHeight(24);
  lang_button_->setMinimumWidth(48);
  lang_button_->setCursor(Qt::PointingHandCursor);
  lang_button_->setStyleSheet(QString::fromUtf8(kLangButtonQss));
  title_row->addWidget(lang_button_);

  settings_button_ = new QToolButton;
  settings_button_->setText(QString::fromUtf8("⚙"));
  settings_button_->setAutoRaise(true);
  settings_button_->setFixedSize(26, 26);
  connect(settings_button_, &QToolButton::clicked, this, &CartesianJogPanel::openSettingsDialog);
  title_row->addWidget(settings_button_);
  layout->addLayout(title_row);

  frame_group_ = new QGroupBox;
  auto * frame_layout = new QFormLayout;
  arm_row_label_ = new QLabel;
  arm_selector_ = new QComboBox;
  arm_selector_->addItems({"左臂", "右臂"});
  frame_layout->addRow(arm_row_label_, arm_selector_);

  base_frame_row_label_ = new QLabel;
  base_frame_selector_ = new QComboBox;
  base_frame_selector_->setEditable(true);
  base_frame_selector_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
  base_frame_selector_->setMinimumContentsLength(10);
  base_frame_selector_->addItems({kControllerBaseFrame, "world"});
  frame_layout->addRow(base_frame_row_label_, base_frame_selector_);

  tool_frame_row_label_ = new QLabel;
  tool_frame_selector_ = new QComboBox;
  tool_frame_selector_->setEditable(true);
  tool_frame_selector_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
  tool_frame_selector_->setMinimumContentsLength(10);
  tool_frame_selector_->addItems(
    {"openarmx_left_link7_pico", "openarmx_left_tool", "openarmx_left_hand_tcp"});
  tool_frame_selector_->setProperty("left_saved_frame", "openarmx_left_link7_pico");
  tool_frame_selector_->setProperty("right_saved_frame", "openarmx_right_link7_pico");
  frame_layout->addRow(tool_frame_row_label_, tool_frame_selector_);

  ref_mode_row_label_ = new QLabel;
  reference_mode_selector_ = new QComboBox;
  reference_mode_selector_->addItem("Base Frame", "base");
  reference_mode_selector_->addItem("Tool Frame", "tool");
  frame_layout->addRow(ref_mode_row_label_, reference_mode_selector_);
  frame_group_->setLayout(frame_layout);
  layout->addWidget(frame_group_);

  jog_group_ = new QGroupBox;
  auto * jog_layout = new QGridLayout;
  jog_layout->setColumnStretch(1, 1);
  jog_layout->setColumnStretch(2, 1);
  const QStringList names = {"X", "Y", "Z", "Rx", "Ry", "Rz"};
  for (std::size_t i = 0; i < AxisCount; ++i) {
    auto * axis_label = new QLabel(names[static_cast<int>(i)]);
    axis_labels_[i] = axis_label;
    const std::size_t color_axis = i % 3;
    if (color_axis == 0) {
      axis_label->setStyleSheet("QLabel { color: #d32f2f; font-weight: bold; }");
    } else if (color_axis == 1) {
      axis_label->setStyleSheet("QLabel { color: #2e7d32; font-weight: bold; }");
    } else {
      axis_label->setStyleSheet("QLabel { color: #1976d2; font-weight: bold; }");
    }
    jog_layout->addWidget(axis_label, static_cast<int>(i), 0);
    auto * minus_button = makeHoldButton("−", static_cast<Axis>(i), -1.0);
    auto * plus_button = makeHoldButton("+", static_cast<Axis>(i), 1.0);
    jog_buttons_[i * 2] = minus_button;
    jog_buttons_[i * 2 + 1] = plus_button;
    jog_layout->addWidget(minus_button, static_cast<int>(i), 1);
    jog_layout->addWidget(plus_button, static_cast<int>(i), 2);
  }
  jog_group_->setLayout(jog_layout);
  layout->addWidget(jog_group_);

  auto * linear_row = new QHBoxLayout;
  linear_speed_title_label_ = new QLabel;
  linear_row->addWidget(linear_speed_title_label_);
  linear_speed_slider_ = new QSlider(Qt::Horizontal);
  linear_speed_slider_->setRange(1, 500);
  linear_speed_slider_->setValue(linear_speed_tenth_mm_s_);
  linear_speed_label_ = new QLabel;
  linear_speed_label_->setMinimumWidth(62);
  linear_speed_label_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  linear_row->addWidget(linear_speed_slider_, 1);
  linear_row->addWidget(linear_speed_label_);
  layout->addLayout(linear_row);

  auto * angular_row = new QHBoxLayout;
  angular_speed_title_label_ = new QLabel;
  angular_row->addWidget(angular_speed_title_label_);
  angular_speed_slider_ = new QSlider(Qt::Horizontal);
  angular_speed_slider_->setRange(1, 450);
  angular_speed_slider_->setValue(angular_speed_tenth_deg_s_);
  angular_speed_label_ = new QLabel;
  angular_speed_label_->setMinimumWidth(68);
  angular_speed_label_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  angular_row->addWidget(angular_speed_slider_, 1);
  angular_row->addWidget(angular_speed_label_);
  layout->addLayout(angular_row);

  state_group_ = new QGroupBox;
  auto * state_layout = new QVBoxLayout;
  xyz_label_ = new QLabel("<b><span style='color:#d32f2f'>X</span>, "
    "<span style='color:#2e7d32'>Y</span>, <span style='color:#1976d2'>Z</span></b>: -- mm");
  rpy_label_ = new QLabel("<b><span style='color:#d32f2f'>Rx</span>, "
    "<span style='color:#2e7d32'>Ry</span>, <span style='color:#1976d2'>Rz</span></b>: -- deg");
  xyz_label_->setTextFormat(Qt::RichText);
  rpy_label_->setTextFormat(Qt::RichText);
  xyz_label_->setWordWrap(true);
  rpy_label_->setWordWrap(true);
  tf_status_label_ = new QLabel;
  tf_status_label_->setWordWrap(true);
  state_layout->addWidget(xyz_label_);
  state_layout->addWidget(rpy_label_);
  state_layout->addWidget(tf_status_label_);
  state_group_->setLayout(state_layout);
  layout->addWidget(state_group_);

  status_label_ = new QLabel;
  status_label_->setWordWrap(true);
  layout->addWidget(status_label_);
  layout->addStretch(1);

  auto * content_widget = new QWidget;
  content_widget->setLayout(layout);

  auto * scroll_area = new QScrollArea;
  scroll_area->setWidget(content_widget);
  scroll_area->setWidgetResizable(true);
  scroll_area->setFrameShape(QFrame::NoFrame);
  scroll_area->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);

  auto * outer_layout = new QVBoxLayout;
  outer_layout->setContentsMargins(0, 0, 0, 0);
  outer_layout->addWidget(scroll_area);
  setLayout(outer_layout);

  connect(arm_selector_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &CartesianJogPanel::onArmChanged);
  connect(base_frame_selector_, &QComboBox::currentTextChanged, this, &CartesianJogPanel::onBaseFrameChanged);
  connect(tool_frame_selector_, &QComboBox::currentTextChanged, this, &CartesianJogPanel::onToolFrameChanged);
  connect(reference_mode_selector_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &CartesianJogPanel::onReferenceModeChanged);
  connect(linear_speed_slider_, &QSlider::valueChanged, this, &CartesianJogPanel::onLinearSpeedChanged);
  connect(angular_speed_slider_, &QSlider::valueChanged, this, &CartesianJogPanel::onAngularSpeedChanged);
  connect(lang_button_, &QToolButton::toggled, this, [this](bool checked) {
    if (english_ != checked) {
      english_ = checked;
      applyLanguage();
      Q_EMIT configChanged();
    }
  });
  onLinearSpeedChanged(linear_speed_tenth_mm_s_);
  onAngularSpeedChanged(angular_speed_tenth_deg_s_);
  applyLanguage();
  updateControlAvailability();
}

void CartesianJogPanel::applyLanguage()
{
  if (title_label_) {
    title_label_->setText(trUi("<b>OpenArmX 笛卡尔点动</b>", "<b>OpenArmX Cartesian Jog</b>"));
  }
  if (lang_button_) {
    lang_button_->setToolTip(trUi(
      "当前：中文（点击切换为英文）",
      "Current: English (Click for Chinese)"));
  }
  if (settings_button_) {
    settings_button_->setToolTip(trUi("显示配置", "Display Settings"));
  }
  if (frame_group_) frame_group_->setTitle(trUi("输入与参考坐标系", "Input && Reference Frames"));
  if (arm_row_label_) arm_row_label_->setText(trUi("机械臂", "Arm"));
  if (arm_selector_) {
    QSignalBlocker blocker(arm_selector_);
    arm_selector_->setItemText(0, trUi("左臂", "Left Arm"));
    arm_selector_->setItemText(1, trUi("右臂", "Right Arm"));
  }
  if (base_frame_row_label_) base_frame_row_label_->setText(trUi("基座 Frame", "Base Frame"));
  if (tool_frame_row_label_) tool_frame_row_label_->setText(trUi("工具 Frame", "Tool Frame"));
  if (ref_mode_row_label_) ref_mode_row_label_->setText(trUi("点动参考", "Jog Reference"));
  if (jog_group_) {
    jog_group_->setTitle(trUi(
      "实时 XYZ/RPY 点动（250Hz 直连）",
      "Live XYZ/RPY Jog (250Hz RT)"));
  }
  for (std::size_t i = 0; i < AxisCount; ++i) {
    if (!axis_labels_[i]) continue;
    const std::size_t color_axis = i % 3;
    if (color_axis == 0) {
      axis_labels_[i]->setToolTip(trUi("X / Rx：TF 红色轴", "X / Rx: TF Red Axis"));
    } else if (color_axis == 1) {
      axis_labels_[i]->setToolTip(trUi("Y / Ry：TF 绿色轴", "Y / Ry: TF Green Axis"));
    } else {
      axis_labels_[i]->setToolTip(trUi("Z / Rz：TF 蓝色轴", "Z / Rz: TF Blue Axis"));
    }
  }
  if (linear_speed_title_label_) linear_speed_title_label_->setText(trUi("平移速度", "Linear Speed"));
  if (angular_speed_title_label_) angular_speed_title_label_->setText(trUi("旋转速度", "Angular Speed"));
  if (state_group_) state_group_->setTitle(trUi("当前工具位姿（TF）", "Current Tool Pose (TF)"));
  if (settings_dialog_) {
    settings_dialog_->setWindowTitle(trUi("笛卡尔点动显示配置", "Cartesian Jog Display Settings"));
  }
  if (show_base_frame_check_) show_base_frame_check_->setText(trUi("显示基座坐标系 (Base Frame)", "Show Base Frame"));
  if (show_tool_frame_check_) show_tool_frame_check_->setText(trUi("显示工具坐标系 (Tool Frame)", "Show Tool Frame"));
  if (highlight_reference_check_) highlight_reference_check_->setText(trUi("高亮当前点动参考系", "Highlight Jog Reference"));
  if (show_axis_labels_check_) show_axis_labels_check_->setText(trUi("显示 XYZ 轴标签", "Show XYZ Axis Labels"));
  if (settings_close_button_) settings_close_button_->setText(trUi("关闭", "Close"));
  if (tf_status_label_) {
    if (!node_) {
      setTextIfChanged(tf_status_label_, trUi("TF: 等待", "TF: Waiting"));
    } else if (tf_available_) {
      setTextIfChanged(tf_status_label_, trUi("TF: %1 → %2 已连接", "TF: %1 → %2 Connected")
        .arg(QString::fromStdString(selectedBaseFrame()), QString::fromStdString(selectedToolFrame())));
    } else {
      setTextIfChanged(tf_status_label_, trUi("TF: 不可用", "TF: Unavailable"));
    }
  }
  if (!node_) {
    setStatus(trUi("状态：未初始化", "Status: Not initialized"));
  } else {
    refreshConnectionStatusText();
  }
}

QPushButton * CartesianJogPanel::makeHoldButton(const QString & text, Axis axis, double sign)
{
  auto * button = new HoldButton(text);
  button->setMinimumWidth(34);
  button->setMinimumHeight(28);
  connect(button, &QPushButton::pressed, this, [this, axis, sign]() { setHeld(axis, sign, true); });
  connect(button, &QPushButton::released, this, [this, axis, sign]() { setHeld(axis, sign, false); });
  button->on_leave = [this, axis, sign]() { setHeld(axis, sign, false); };
  return button;
}

void CartesianJogPanel::setHeld(Axis axis, double sign, bool held)
{
  if (held && (reference_update_pending_ || backend_state_ == BackendState::Unavailable)) {
    setStatus(trUi(
      "250Hz 实时笛卡尔控制器未就绪或参考系正在切换，暂不能点动",
      "250Hz RT Cartesian controller not ready or reference frame switching"), true);
    return;
  }
  if (held && !tf_available_) {
    setStatus(trUi("无法点动：当前 base/tool TF 不可用", "Cannot jog: base/tool TF unavailable"), true);
    return;
  }
  bool should_stop = false;
  bool started_new_session = false;
  bool same_blocked_repress = false;
  {
    std::lock_guard<std::mutex> lock(jog_mutex_);
    const int next_side = arm_selector_ ? arm_selector_->currentIndex() : 0;
    if (held && !session_active_) {
      const auto source = channels_[next_side]->begin();
      if (source != Source::Idle) {
        showBusy(source);
        return;
      }
      tf2::Transform cur_tf;
      ControllerPoseSample ctrl_sample;
      {
        std::lock_guard<std::mutex> tf_lock(tf_mutex_);
        cur_tf = latest_tf_;
        ctrl_sample = ctrl_current_poses_[next_side];
      }
      if (tf_buffer_) {
        try {
          const auto live_tf = tf_buffer_->lookupTransform(
            selectedBaseFrame(), selectedToolFrame(), tf2::TimePointZero);
          tf2::fromMsg(live_tf.transform, cur_tf);
        } catch (const tf2::TransformException &) {
        }
      }
      if (blocked_direction_valid_ &&
          blocked_side_ == next_side &&
          blocked_axis_ == static_cast<std::size_t>(axis) &&
          blocked_sign_ * sign > 0.0 &&
          (cur_tf.getOrigin() - blocked_origin_).length() < 1e-3)
      {
        same_blocked_repress = true;
      } else {
        blocked_direction_valid_ = false;
      }
      const auto now_steady = std::chrono::steady_clock::now();
      const bool ctrl_pose_fresh =
        (backend_state_ == BackendState::Active) && ctrl_sample.valid &&
        (now_steady - ctrl_sample.arrival <= std::chrono::milliseconds(250));
      rt_tool_to_tip_.setIdentity();
      rt_ctrl_base_to_sel_base_.setIdentity();
      rt_controller_base_frame_ =
        (ctrl_pose_fresh && !ctrl_sample.frame_id.empty())
          ? ctrl_sample.frame_id
          : kControllerBaseFrame;
      if (tf_buffer_) {
        const std::string tip_frame =
          std::string("openarmx_") + (next_side == 0 ? "left" : "right") + "_link7_pico";
        const std::string sel_tool = selectedToolFrame();
        if (!sel_tool.empty() && sel_tool != tip_frame) {
          try {
            const auto tf_msg = tf_buffer_->lookupTransform(sel_tool, tip_frame, tf2::TimePointZero);
            tf2::fromMsg(tf_msg.transform, rt_tool_to_tip_);
          } catch (const tf2::TransformException &) {
            rt_tool_to_tip_.setIdentity();
          }
        }
        const std::string sel_base = selectedBaseFrame();
        if (!sel_base.empty() && sel_base != rt_controller_base_frame_) {
          try {
            const auto tf_msg = tf_buffer_->lookupTransform(
              rt_controller_base_frame_, sel_base, tf2::TimePointZero);
            tf2::fromMsg(tf_msg.transform, rt_ctrl_base_to_sel_base_);
          } catch (const tf2::TransformException &) {
            rt_ctrl_base_to_sel_base_.setIdentity();
            if (!ctrl_pose_fresh) {
              rt_controller_base_frame_ = sel_base;
            }
          }
        }
      }
      if (ctrl_pose_fresh) {
        // Bumplessly anchor to the RT controller's own FK(q_ref_) so MIT gravity sag
        // or tracking_leash offset never pulls the arm backward on press / axis switch.
        desired_pose_ =
          rt_ctrl_base_to_sel_base_.inverse() * ctrl_sample.pose * rt_tool_to_tip_.inverse();
      } else {
        desired_pose_ = cur_tf;
      }
      nonconverged_stop_ = same_blocked_repress;
      session_active_ = true;
      started_new_session = true;
      last_tick_ = std::chrono::steady_clock::now();
    }
    held_[axis] = held ? sign : 0.0;
    jog_side_ = next_side;
    jog_tool_mode_ = reference_mode_selector_ &&
      reference_mode_selector_->currentData().toString() == "tool";
    should_stop = !anyHeld();
  }

  if (same_blocked_repress && !active_controller_.empty()) {
    setStatus(QString("控制器 [%1] 严格模式下该方向已达极限/解耦边界，已锁定原地不动（请向反方向或其他可达轴点动）")
      .arg(QString::fromStdString(active_controller_)), true);
  } else if (started_new_session && !active_controller_.empty()) {
    refreshConnectionStatusText();
  }

  if (!should_stop) {
    publishTargetPose();
    updateJogButtonStyles();
  } else {
    stopMotion();
  }
}

void CartesianJogPanel::updateJogButtonStyles()
{
  std::array<double, AxisCount> held_snapshot{};
  bool active = false;
  bool halted_warning = false;
  {
    std::lock_guard<std::mutex> lock(jog_mutex_);
    held_snapshot = held_;
    active = session_active_;
    halted_warning = nonconverged_stop_;
  }
  const QString held_css = QString::fromUtf8(halted_warning ? kJogWarningQss : kJogActiveQss);
  for (std::size_t i = 0; i < AxisCount; ++i) {
    const bool minus_held = active && held_snapshot[i] < -0.5;
    const bool plus_held = active && held_snapshot[i] > 0.5;
    setStyleSheetIfChanged(jog_buttons_[i * 2], minus_held ? held_css : QString());
    setStyleSheetIfChanged(jog_buttons_[i * 2 + 1], plus_held ? held_css : QString());
  }
}

void CartesianJogPanel::clearHeld()
{
  {
    std::lock_guard<std::mutex> lock(jog_mutex_);
    held_.fill(0.0);
  }
  updateJogButtonStyles();
}

void CartesianJogPanel::stopMotion()
{
  bool was_nonconverged_stop = false;
  {
    std::lock_guard<std::mutex> lock(jog_mutex_);
    held_.fill(0.0);
    if (session_active_) channels_[jog_side_]->end();
    was_nonconverged_stop = nonconverged_stop_;
    session_active_ = false;
    nonconverged_stop_ = false;
    rt_blocked_ticks_ = 0;
  }
  updateJogButtonStyles();
  if (was_nonconverged_stop && !active_controller_.empty()) {
    setStatus(QString("上次点动因控制器 [%1] 未收敛已停止；已松开，可向可达方向继续点动")
      .arg(QString::fromStdString(active_controller_)), true);
  }
}

void CartesianJogPanel::publishTargetPose()
{
  if (!rclcpp::ok() || !tf_node_) {
    return;
  }
  int side = 0;
  tf2::Transform desired;
  tf2::Transform tool_to_tip;
  tf2::Transform base_xf;
  std::string frame_id;
  {
    std::lock_guard<std::mutex> lock(jog_mutex_);
    side = std::clamp(jog_side_, 0, 1);
    desired = desired_pose_;
    tool_to_tip = rt_tool_to_tip_;
    base_xf = rt_ctrl_base_to_sel_base_;
    frame_id = rt_controller_base_frame_;
  }
  if (!channels_[side]) {
    return;
  }
  const tf2::Transform tip_target = base_xf * desired * tool_to_tip;
  geometry_msgs::msg::PoseStamped msg;
  msg.header.stamp = tf_node_->get_clock()->now();
  msg.header.frame_id = frame_id;
  msg.pose.position.x = tip_target.getOrigin().x();
  msg.pose.position.y = tip_target.getOrigin().y();
  msg.pose.position.z = tip_target.getOrigin().z();
  msg.pose.orientation = tf2::toMsg(tip_target.getRotation());
  channels_[side]->publish(msg);
}

void CartesianJogPanel::rosJogTick()
{
  if (!rclcpp::ok() || !tf_node_) {
    return;
  }
  bool tf_ok = false;
  tf2::Transform cur_tf;
  std::array<ControllerPoseSample, 2> ctrl_samples{};
  {
    std::lock_guard<std::mutex> tf_lock(tf_mutex_);
    tf_ok = latest_tf_available_;
    cur_tf = latest_tf_;
    ctrl_samples = ctrl_current_poses_;
  }

  bool do_jog = false;
  int side = 0;
  tf2::Transform desired;
  tf2::Transform tool_to_tip;
  tf2::Transform base_xf;
  std::string frame_id;
  {
    std::lock_guard<std::mutex> lock(jog_mutex_);
    if (session_active_ && anyHeld() && tf_ok) {
      const auto now = std::chrono::steady_clock::now();
      double dt = std::chrono::duration<double>(now - last_tick_).count();
      last_tick_ = now;
      dt = cartesian::tickSeconds(dt);
      side = std::clamp(jog_side_, 0, 1);
      if (!nonconverged_stop_) {
        integrateDesiredPose(dt);
        // Tether open-loop integrated target within the controller's feedback horizon (80 mm / 20 deg)
        // so holding a button into a workspace or joint limit in best_effort mode never winds up far ahead.
        constexpr double kMaxLinearLeadM = 0.08;
        constexpr double kMaxAngularLeadRad = 0.35;
        const auto & cs = ctrl_samples[side];
        const bool cs_fresh =
          (backend_state_ == BackendState::Active) && cs.valid &&
          (now - cs.arrival <= std::chrono::milliseconds(250));
        const tf2::Transform ref_pose = cs_fresh
          ? (rt_ctrl_base_to_sel_base_.inverse() * cs.pose * rt_tool_to_tip_.inverse())
          : cur_tf;
        const tf2::Vector3 dp = desired_pose_.getOrigin() - ref_pose.getOrigin();
        const double dp_len = dp.length();
        if (std::isfinite(dp_len) && dp_len > kMaxLinearLeadM) {
          desired_pose_.setOrigin(ref_pose.getOrigin() + dp * (kMaxLinearLeadM / dp_len));
        }
        const tf2::Quaternion q_ref_r = ref_pose.getRotation().normalized();
        tf2::Quaternion q_des_r = desired_pose_.getRotation().normalized();
        double dot = q_ref_r.x() * q_des_r.x() + q_ref_r.y() * q_des_r.y() +
          q_ref_r.z() * q_des_r.z() + q_ref_r.w() * q_des_r.w();
        if (dot < 0.0) {
          q_des_r = tf2::Quaternion(-q_des_r.x(), -q_des_r.y(), -q_des_r.z(), -q_des_r.w());
          dot = -dot;
        }
        const double ang = 2.0 * std::acos(std::clamp(dot, 0.0, 1.0));
        if (std::isfinite(ang) && ang > kMaxAngularLeadRad) {
          desired_pose_.setRotation(q_ref_r.slerp(q_des_r, kMaxAngularLeadRad / ang).normalized());
        }
      }
      desired = desired_pose_;
      tool_to_tip = rt_tool_to_tip_;
      base_xf = rt_ctrl_base_to_sel_base_;
      frame_id = rt_controller_base_frame_;
      do_jog = true;
    }
  }

  if (do_jog && channels_[side]) {
    const tf2::Transform tip_target = base_xf * desired * tool_to_tip;
    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp = tf_node_->get_clock()->now();
    msg.header.frame_id = frame_id;
    msg.pose.position.x = tip_target.getOrigin().x();
    msg.pose.position.y = tip_target.getOrigin().y();
    msg.pose.position.z = tip_target.getOrigin().z();
    msg.pose.orientation = tf2::toMsg(tip_target.getRotation());
    channels_[side]->publish(msg);
  }
}

void CartesianJogPanel::integrateDesiredPose(double dt)
{
  cartesian::integrate(
    desired_pose_, held_, jog_tool_mode_,
    cartesian::linearSpeed(linear_speed_tenth_mm_s_) * dt,
    cartesian::angularSpeed(angular_speed_tenth_deg_s_) * dt);
}

void CartesianJogPanel::updateTfDisplay()
{
  tf2::Transform transform;
  bool available = false;
  {
    std::lock_guard<std::mutex> lock(tf_mutex_);
    transform = latest_tf_;
    available = latest_tf_available_;
  }
  if (available) {
    const auto & t = transform.getOrigin();
    const auto & q = transform.getRotation();
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
    if (xyz_label_) {
      setTextIfChanged(xyz_label_, QString(
        "<b><span style='color:#d32f2f'>X</span>: %1, "
        "<span style='color:#2e7d32'>Y</span>: %2, "
        "<span style='color:#1976d2'>Z</span>: %3 mm</b>")
        .arg(t.x() * 1000.0, 0, 'f', 2)
        .arg(t.y() * 1000.0, 0, 'f', 2)
        .arg(t.z() * 1000.0, 0, 'f', 2));
    }
    if (rpy_label_) {
      setTextIfChanged(rpy_label_, QString(
        "<b><span style='color:#d32f2f'>Rx</span>: %1, "
        "<span style='color:#2e7d32'>Ry</span>: %2, "
        "<span style='color:#1976d2'>Rz</span>: %3 deg</b>")
        .arg(roll * 180.0 / kPi, 0, 'f', 2)
        .arg(pitch * 180.0 / kPi, 0, 'f', 2)
        .arg(yaw * 180.0 / kPi, 0, 'f', 2));
    }
    if (tf_status_label_) {
      setTextIfChanged(
        tf_status_label_,
        trUi("TF: %1 → %2 已连接", "TF: %1 → %2 Connected").arg(
          QString::fromStdString(selectedBaseFrame()),
          QString::fromStdString(selectedToolFrame())));
      setStyleSheetIfChanged(tf_status_label_, "color:#176b2c;");
    }
    tf_available_ = true;
    if (last_tf_error_) {
      refreshConnectionStatusText();
    }
    last_tf_error_ = false;
  } else {
    tf_available_ = false;
    stopMotion();
    if (tf_status_label_) {
      setTextIfChanged(tf_status_label_, trUi("TF: 不可用", "TF: Unavailable"));
      setStyleSheetIfChanged(tf_status_label_, "color:#a33;");
    }
    if (!last_tf_error_) {
      setStatus(trUi("TF 不可用：等待 base/tool TF", "TF unavailable: waiting for base/tool TF"), true);
    }
    last_tf_error_ = true;
  }
  updateControlAvailability();
}

void CartesianJogPanel::openSettingsDialog()
{
  if (!settings_dialog_) {
    settings_dialog_ = new QDialog(this);
    settings_dialog_->setModal(false);
    auto * dialog_layout = new QVBoxLayout(settings_dialog_);
    show_base_frame_check_ = new QCheckBox;
    show_tool_frame_check_ = new QCheckBox;
    highlight_reference_check_ = new QCheckBox;
    show_axis_labels_check_ = new QCheckBox;
    show_base_frame_check_->setChecked(show_base_frame_);
    show_tool_frame_check_->setChecked(show_tool_frame_);
    highlight_reference_check_->setChecked(highlight_reference_);
    show_axis_labels_check_->setChecked(show_axis_labels_);
    dialog_layout->addWidget(show_base_frame_check_);
    dialog_layout->addWidget(show_tool_frame_check_);
    dialog_layout->addWidget(highlight_reference_check_);
    dialog_layout->addWidget(show_axis_labels_check_);
    settings_close_button_ = new QPushButton;
    dialog_layout->addWidget(settings_close_button_);
    connect(settings_close_button_, &QPushButton::clicked, settings_dialog_, &QDialog::hide);
    connect(show_base_frame_check_, &QCheckBox::toggled, this, [this](bool value) {
      show_base_frame_ = value;
      syncMarkerConfig();
    });
    connect(show_tool_frame_check_, &QCheckBox::toggled, this, [this](bool value) {
      show_tool_frame_ = value;
      syncMarkerConfig();
    });
    connect(highlight_reference_check_, &QCheckBox::toggled, this, [this](bool value) {
      highlight_reference_ = value;
      syncMarkerConfig();
    });
    connect(show_axis_labels_check_, &QCheckBox::toggled, this, [this](bool value) {
      show_axis_labels_ = value;
      syncMarkerConfig();
    });
    applyLanguage();
    settings_dialog_->adjustSize();
  }
  settings_dialog_->show();
  settings_dialog_->raise();
  settings_dialog_->activateWindow();
}

void CartesianJogPanel::syncMarkerConfig()
{
  if (!base_frame_selector_ || !tool_frame_selector_) {
    return;
  }
  std::lock_guard<std::mutex> lock(tf_mutex_);
  marker_base_frame_ = selectedBaseFrame();
  marker_tool_frame_ = selectedToolFrame();
  marker_show_base_frame_ = show_base_frame_;
  marker_show_tool_frame_ = show_tool_frame_;
  marker_highlight_reference_ = highlight_reference_;
  marker_show_axis_labels_ = show_axis_labels_;
  marker_tool_reference_ = reference_mode_selector_ &&
    reference_mode_selector_->currentData().toString() == "tool";
  latest_tf_available_ = false;
}

void CartesianJogPanel::showEvent(QShowEvent * event)
{
  rviz_common::Panel::showEvent(event);
  panel_visible_.store(true);
}

void CartesianJogPanel::hideEvent(QHideEvent * event)
{
  stopMotion();
  panel_visible_.store(false);
  rviz_common::Panel::hideEvent(event);
}

void CartesianJogPanel::publishFrameMarkers()
{
  if (!rclcpp::ok() || !marker_publisher_ || !tf_buffer_) {
    return;
  }
  const auto stamp = tf_node_->get_clock()->now();
  if (!panel_visible_.load()) {
    if (markers_active_) {
      visualization_msgs::msg::MarkerArray clear_array;
      auto clear = makeMarker(
        "", "openarmx_cartesian_jog", 0, visualization_msgs::msg::Marker::CUBE, stamp);
      clear.action = visualization_msgs::msg::Marker::DELETEALL;
      clear_array.markers.push_back(clear);
      marker_publisher_->publish(clear_array);
      published_marker_config_.clear();
      markers_active_ = false;
    }
    return;
  }
  std::string base_frame;
  std::string tool_frame;
  bool show_base;
  bool show_tool;
  bool highlight;
  bool show_labels;
  bool tool_reference;
  {
    std::lock_guard<std::mutex> lock(tf_mutex_);
    base_frame = marker_base_frame_;
    tool_frame = marker_tool_frame_;
    show_base = marker_show_base_frame_;
    show_tool = marker_show_tool_frame_;
    highlight = marker_highlight_reference_;
    show_labels = marker_show_axis_labels_;
    tool_reference = marker_tool_reference_;
  }
  visualization_msgs::msg::MarkerArray array;

  bool available = false;
  try {
    const auto transform = tf_buffer_->lookupTransform(base_frame, tool_frame, tf2::TimePointZero);
    tf2::Quaternion q;
    tf2::fromMsg(transform.transform.rotation, q);
    {
      std::lock_guard<std::mutex> lock(tf_mutex_);
      latest_tf_.setOrigin(tf2::Vector3(
        transform.transform.translation.x, transform.transform.translation.y,
        transform.transform.translation.z));
      latest_tf_.setRotation(q);
      latest_tf_available_ = true;
      available = true;
    }
  } catch (const tf2::TransformException &) {
    std::lock_guard<std::mutex> lock(tf_mutex_);
    latest_tf_available_ = false;
  }
  const std::string config_signature = base_frame + "|" + tool_frame + "|" +
    std::to_string(show_base) + std::to_string(show_tool) + std::to_string(highlight) +
    std::to_string(show_labels) + std::to_string(tool_reference) + std::to_string(available);
  if (config_signature != published_marker_config_) {
    auto clear = makeMarker("", "openarmx_cartesian_jog", 0,
      visualization_msgs::msg::Marker::CUBE, stamp);
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    array.markers.push_back(clear);
    published_marker_config_ = config_signature;
  }

  auto add_frame = [&array, &stamp, show_labels](
    const std::string & frame, const std::string & name, int id_base, bool emphasized,
    const geometry_msgs::msg::Pose & pose) {
      if (frame.empty()) {
        return;
      }
      const double length = emphasized ? 0.22 : 0.15;
      const double width = emphasized ? 0.014 : 0.009;
      for (int axis = 0; axis < 3; ++axis) {
        auto marker = makeMarker(frame, name, id_base + axis, visualization_msgs::msg::Marker::ARROW, stamp);
        marker.pose = pose;
        tf2::Quaternion frame_orientation;
        tf2::fromMsg(pose.orientation, frame_orientation);
        tf2::Quaternion axis_orientation(0.0, 0.0, 0.0, 1.0);
        if (axis == 1) {
          axis_orientation.setRotation(tf2::Vector3(0.0, 0.0, 1.0), kPi / 2.0);
        } else if (axis == 2) {
          axis_orientation.setRotation(tf2::Vector3(0.0, 1.0, 0.0), -kPi / 2.0);
        }
        marker.pose.orientation = tf2::toMsg(frame_orientation * axis_orientation);
        marker.scale.x = length;
        marker.scale.y = width;
        marker.scale.z = width * 1.6;
        marker.color = axisColor(axis);
        array.markers.push_back(marker);
      }
      if (show_labels) {
        for (int axis = 0; axis < 3; ++axis) {
          auto marker = makeMarker(
            frame, name, id_base + 10 + axis, visualization_msgs::msg::Marker::TEXT_VIEW_FACING, stamp);
          marker.pose = pose;
          marker.scale.z = emphasized ? 0.030 : 0.024;
          marker.color = axisColor(axis);
          marker.text = axis == 0 ? "X" : (axis == 1 ? "Y" : "Z");
          tf2::Quaternion frame_orientation;
          tf2::fromMsg(pose.orientation, frame_orientation);
          tf2::Vector3 offset(0.0, 0.0, 0.0);
          if (axis == 0) {
            offset.setX(length * 1.15);
          } else if (axis == 1) {
            offset.setY(length * 1.15);
          } else {
            offset.setZ(length * 1.15);
          }
          offset = tf2::quatRotate(frame_orientation, offset);
          marker.pose.position.x += offset.x();
          marker.pose.position.y += offset.y();
          marker.pose.position.z += offset.z();
          array.markers.push_back(marker);
        }
      }
      auto name_marker = makeMarker(
        frame, name, id_base + 20, visualization_msgs::msg::Marker::TEXT_VIEW_FACING, stamp);
      name_marker.pose = pose;
      name_marker.scale.z = emphasized ? 0.028 : 0.022;
      name_marker.color.r = 1.0F;
      name_marker.color.g = emphasized ? 0.82F : 1.0F;
      name_marker.color.b = emphasized ? 0.10F : 1.0F;
      name_marker.color.a = 1.0F;
      // Avoid spaces in Ogre MovableText to prevent distorted wide spacing across the viewport.
      name_marker.text = emphasized ? ("[REF]\n" + name) : name;
      name_marker.pose.position.z += 0.06;
      array.markers.push_back(name_marker);
      if (emphasized) {
        auto origin = makeMarker(frame, name, id_base + 21, visualization_msgs::msg::Marker::SPHERE, stamp);
        origin.pose = pose;
        origin.scale.x = 0.055;
        origin.scale.y = 0.055;
        origin.scale.z = 0.055;
        origin.color.r = 1.0F;
        origin.color.g = 0.75F;
        origin.color.b = 0.05F;
        origin.color.a = 0.75F;
        array.markers.push_back(origin);
      }
    };

  geometry_msgs::msg::Pose base_pose;
  base_pose.orientation.w = 1.0;
  geometry_msgs::msg::Pose tool_pose;
  tool_pose.orientation.w = 1.0;
  if (available) {
    try {
      const auto transform = tf_buffer_->lookupTransform(base_frame, tool_frame, tf2::TimePointZero);
      tool_pose.position.x = transform.transform.translation.x;
      tool_pose.position.y = transform.transform.translation.y;
      tool_pose.position.z = transform.transform.translation.z;
      tool_pose.orientation = transform.transform.rotation;
    } catch (const tf2::TransformException &) {
      available = false;
    }
  }
  if (show_base) {
    add_frame(base_frame, base_frame, 0, highlight && !tool_reference, base_pose);
  }
  if (show_tool && available) {
    add_frame(base_frame, tool_frame, 100, highlight && tool_reference, tool_pose);
  }
  marker_publisher_->publish(array);
  markers_active_ = true;
}

void CartesianJogPanel::ensureMarkerDisplay()
{
  auto * manager = dynamic_cast<rviz_common::VisualizationManager *>(getDisplayContext());
  if (!manager || marker_display_) {
    return;
  }
  auto * root = manager->getRootDisplayGroup();
  if (root) {
    for (int index = 0; index < root->numChildren(); ++index) {
      auto * display = dynamic_cast<rviz_common::Display *>(root->childAtUnchecked(index));
      if (display && display->getName() == "Cartesian Jog Frames") {
        marker_display_ = display;
        break;
      }
    }
  }
  if (!marker_display_) {
    marker_display_ = manager->createDisplay(
      "rviz_default_plugins/MarkerArray", "Cartesian Jog Frames", true);
  }
  if (!marker_display_) {
    return;
  }
  if (auto * topic = marker_display_->subProp("Topic")) {
    topic->setValue(QString::fromUtf8(kMarkerTopic));
  }
  marker_display_->setEnabled(true);
}

void CartesianJogPanel::showBusy(Source source)
{
  busy_shown_ = true;
  const auto arm = selectedArm() == "left" ? trUi("左臂", "Left arm") : trUi("右臂", "Right arm");
  if (source == Source::Unavailable) {
    setStatus(trUi("%1通道互斥检查失败", "%1 channel lock unavailable").arg(arm), true);
    return;
  }
  const auto owner = source == Source::Web ? QStringLiteral("Web GUI") :
    source == Source::Rviz ? QStringLiteral("RViz") : trUi("其他控制端", "another client");
  setStatus(trUi("%1笛卡尔通道由 %2 占用，请等待释放后重新按下",
                 "%1 Cartesian control busy (%2). Press again after release.").arg(arm, owner), true);
}

void CartesianJogPanel::updateControlAvailability()
{
  if (base_frame_selector_) {
    base_frame_selector_->setEnabled(!reference_update_pending_);
  }
  if (tool_frame_selector_) {
    tool_frame_selector_->setEnabled(!reference_update_pending_);
  }
  if (reference_mode_selector_) {
    reference_mode_selector_->setEnabled(!reference_update_pending_);
  }
  const auto& channel = channels_[selectedArm() == "left" ? 0 : 1];
  const auto activity = channel ? channel->activity() : Source::Idle;
  if (activity != Source::Idle) {
    stopMotion();
    showBusy(activity);
  } else if (busy_shown_) {
    busy_shown_ = false;
    refreshConnectionStatusText();
  }
  const bool ready = channel && activity == Source::Idle && tf_available_ &&
    backend_state_ != BackendState::Unavailable &&
    !reference_update_pending_;
  for (auto * button : jog_buttons_) {
    if (button) {
      button->setEnabled(ready);
    }
  }
}

void CartesianJogPanel::onArmChanged(int)
{
  if (updating_selectors_) {
    return;
  }
  stopMotion();
  updating_selectors_ = true;
  const bool right = arm_selector_->currentIndex() == 1;
  tool_frame_selector_->clear();
  tool_frame_selector_->addItems(right ?
    QStringList{"openarmx_right_link7_pico", "openarmx_right_tool", "openarmx_right_hand_tcp"} :
    QStringList{"openarmx_left_link7_pico", "openarmx_left_tool", "openarmx_left_hand_tcp"});
  const QString saved = tool_frame_selector_->property(
    right ? "right_saved_frame" : "left_saved_frame").toString();
  if (!saved.isEmpty()) {
    tool_frame_selector_->setCurrentText(saved);
  }
  updating_selectors_ = false;
  syncMarkerConfig();
  next_discovery_time_ = std::chrono::steady_clock::time_point{};
  discoverCartesianController();
  refreshConnectionStatusText();
}

void CartesianJogPanel::onBaseFrameChanged(const QString &)
{
  if (!updating_selectors_) {
    stopMotion();
    syncMarkerConfig();
    refreshConnectionStatusText();
  }
}

void CartesianJogPanel::onToolFrameChanged(const QString &)
{
  if (!updating_selectors_) {
    stopMotion();
    if (tool_frame_selector_) {
      tool_frame_selector_->setProperty(
        arm_selector_ && arm_selector_->currentIndex() == 0 ? "left_saved_frame" : "right_saved_frame",
        tool_frame_selector_->currentText());
    }
    syncMarkerConfig();
    refreshConnectionStatusText();
  }
}

void CartesianJogPanel::onReferenceModeChanged(int)
{
  stopMotion();
  syncMarkerConfig();
  reference_update_pending_ = true;
  updateControlAvailability();
  setStatus("点动参考已切换，正在刷新参考坐标");
  QTimer::singleShot(120, this, [this]() {
    reference_update_pending_ = false;
    updateControlAvailability();
    if (tf_available_ && backend_state_ != BackendState::Unavailable) {
      refreshConnectionStatusText();
    } else if (!tf_available_) {
      setStatus("参考系已切换，等待当前工具 TF 可用", true);
    } else {
      refreshConnectionStatusText();
    }
  });
}

void CartesianJogPanel::onLinearSpeedChanged(int value)
{
  {
    std::lock_guard<std::mutex> lock(jog_mutex_);
    linear_speed_tenth_mm_s_ = value;
  }
  if (linear_speed_label_) {
    linear_speed_label_->setText(QString("%1 mm/s").arg(value * 0.1, 0, 'f', 1));
  }
}

void CartesianJogPanel::onAngularSpeedChanged(int value)
{
  {
    std::lock_guard<std::mutex> lock(jog_mutex_);
    angular_speed_tenth_deg_s_ = value;
  }
  if (angular_speed_label_) {
    angular_speed_label_->setText(QString("%1 deg/s").arg(value * 0.1, 0, 'f', 1));
  }
}

std::string CartesianJogPanel::selectedArm() const
{
  return arm_selector_ && arm_selector_->currentIndex() == 1 ? "right" : "left";
}

std::string CartesianJogPanel::selectedToolFrame() const
{
  return tool_frame_selector_ ? tool_frame_selector_->currentText().toStdString() : "";
}

std::string CartesianJogPanel::selectedBaseFrame() const
{
  return base_frame_selector_ ? base_frame_selector_->currentText().toStdString() : "";
}

bool CartesianJogPanel::anyHeld() const
{
  return std::any_of(held_.begin(), held_.end(), [](double value) { return std::abs(value) > 0.5; });
}

void CartesianJogPanel::onCurrentPose(
  int side, const geometry_msgs::msg::PoseStamped::SharedPtr message)
{
  if (!message || side < 0 || side > 1) {
    return;
  }
  const auto & p = message->pose.position;
  const auto & o = message->pose.orientation;
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
      !std::isfinite(o.x) || !std::isfinite(o.y) || !std::isfinite(o.z) || !std::isfinite(o.w))
  {
    return;
  }
  tf2::Quaternion q(o.x, o.y, o.z, o.w);
  const double n2 = q.length2();
  if (!std::isfinite(n2) || n2 < 1e-12) {
    return;
  }
  q.normalize();
  std::lock_guard<std::mutex> lock(tf_mutex_);
  auto & dst = ctrl_current_poses_[static_cast<std::size_t>(side)];
  dst.pose.setOrigin(tf2::Vector3(p.x, p.y, p.z));
  dst.pose.setRotation(q);
  dst.frame_id = message->header.frame_id.empty() ? kControllerBaseFrame : message->header.frame_id;
  dst.arrival = std::chrono::steady_clock::now();
  dst.valid = true;
}

void CartesianJogPanel::onDiagnostics(const std_msgs::msg::Float64MultiArray::SharedPtr message)
{
  if (!message || active_controller_.empty()) {
    return;
  }
  const auto & d = message->data;
  if (d.size() < 20) {
    return;
  }
  int side = 0;
  bool active_jog = false;
  bool already_stopped = false;
  {
    std::lock_guard<std::mutex> lock(jog_mutex_);
    side = std::clamp(jog_side_, 0, 1);
    active_jog = session_active_ && anyHeld();
    already_stopped = nonconverged_stop_;
  }

  const long policy = std::lround(d[18]);
  const bool blocked = d[19] >= 0.5;
  if (blocked) {
    ++rt_blocked_ticks_;
  } else {
    rt_blocked_ticks_ = 0;
  }

  if (policy == 0) {
    std::lock_guard<std::mutex> lock(jog_mutex_);
    blocked_direction_valid_ = false;
    return;
  }
  if (!active_jog || already_stopped) {
    return;
  }

  const bool strict_tripped = (policy == 2 && rt_blocked_ticks_ >= 1);
  const bool hold_exceeded = (policy == 1 && rt_blocked_ticks_ > 8);
  if (!strict_tripped && !hold_exceeded) {
    return;
  }

  tf2::Vector3 cur_origin(0.0, 0.0, 0.0);
  {
    std::lock_guard<std::mutex> tf_lock(tf_mutex_);
    cur_origin = latest_tf_.getOrigin();
  }
  {
    std::lock_guard<std::mutex> lock(jog_mutex_);
    if (!session_active_ || !anyHeld() || nonconverged_stop_) {
      return;
    }
    nonconverged_stop_ = true;
    int held_count = 0;
    std::size_t single_axis = 0;
    double single_sign = 0.0;
    for (std::size_t i = 0; i < AxisCount; ++i) {
      if (std::abs(held_[i]) > 0.5) {
        ++held_count;
        single_axis = i;
        single_sign = held_[i];
      }
    }
    if (held_count == 1) {
      blocked_direction_valid_ = true;
      blocked_side_ = side;
      blocked_axis_ = single_axis;
      blocked_sign_ = single_sign;
      blocked_origin_ = cur_origin;
    }
  }
  updateJogButtonStyles();
  const QString mode_label = strict_tripped
    ? trUi("严格停止", "strict stop")
    : trUi("回退超限停止", "fallback limit stop");
  setStatus(
    trUi("控制器 [%1] 到达解耦/可达极限：已触发%2（请松开按钮后向反方向或其他可达轴点动）",
         "Controller [%1] reached reachability/limit boundary: %2 (release and jog away)")
      .arg(QString::fromStdString(active_controller_), mode_label),
    true);
}

void CartesianJogPanel::setStatus(const QString & text, bool error)
{
  if (!status_label_) {
    return;
  }
  setTextIfChanged(status_label_, text);
  setStyleSheetIfChanged(status_label_, error ? "color:#a33;" : "color:#164;");
}

}  // namespace openarmx_cartesian_jog_panel

PLUGINLIB_EXPORT_CLASS(openarmx_cartesian_jog_panel::CartesianJogPanel, rviz_common::Panel)
