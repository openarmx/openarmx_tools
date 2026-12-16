#include "openarmx_repeatability_panel/repeatability_panel.hpp"
#include <QAbstractSpinBox>
#include <QDateTime>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QFrame>
#include <QGridLayout>
#include <QHeaderView>
#include <QInputDialog>
#include <QMenu>
#include <QMessageBox>
#include <QPointer>
#include <QSaveFile>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QStandardPaths>
#include <QUuid>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <tinyxml2.h>
#include <urdf/model.h>
#include <yaml-cpp/yaml.h>
namespace openarmx_repeatability_panel {
namespace {
constexpr double kDeg = 57.29577951308232;
constexpr const char *kPanelButtonQss =
    "QPushButton { padding: 4px 8px; border: 1px solid #cbd5e1; border-radius: 4px; "
    "background-color: #f8fafc; color: #1e293b; }"
    "QPushButton:hover { background-color: #e2e8f0; border-color: #94a3b8; }"
    "QPushButton:pressed { background-color: #cbd5e1; border-color: #64748b; }"
    "QPushButton:disabled { background-color: #e5e7eb; color: #9ca3af; border-color: #d1d5db; }";
constexpr const char *kLangButtonQss =
    "QToolButton { padding: 2px 7px; border: 1px solid #cbd5e1; border-radius: 4px; "
    "background-color: #f8fafc; color: #334155; font-size: 11px; font-weight: 600; }"
    "QToolButton:hover { background-color: #e2e8f0; border-color: #94a3b8; }"
    "QToolButton:checked { background-color: #dbeafe; color: #1d4ed8; border-color: #93c5fd; }"
    "QToolButton:checked:hover { background-color: #bfdbfe; border-color: #60a5fa; }";

void setStyleSheetIfChanged(QWidget *w, const QString &css) {
  if (w && w->styleSheet() != css) {
    w->setStyleSheet(css);
  }
}

void setTextIfChanged(QLabel *l, const QString &text) {
  if (l && l->text() != text) {
    l->setText(text);
  }
}

QString actionPath(const std::string &n) {
  return QString::fromStdString(n + "/follow_joint_trajectory");
}
QString csvq(QString s) { return "\"" + s.replace("\"", "\"\"") + "\""; }
} // namespace
RepeatabilityPanel::RepeatabilityPanel(QWidget *p) : rviz_common::Panel(p) {
  setStyleSheet(QString::fromUtf8(kPanelButtonQss));
  arms_ = {{"左臂", "left_joint_trajectory_controller", "openarmx_left_"},
           {"右臂", "right_joint_trajectory_controller", "openarmx_right_"}};
  auto *outer = new QVBoxLayout(this);
  outer->setContentsMargins(0, 0, 0, 0);
  auto *scroll = new QScrollArea(this);
  scroll->setWidgetResizable(true);
  scroll->setFrameShape(QFrame::NoFrame);
  scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  auto *content = new QWidget(scroll);
  auto *r = new QVBoxLayout(content);
  r->setContentsMargins(6, 6, 6, 6);
  r->setSpacing(6);
  auto *t = new QHBoxLayout();
  arm_label_ = new QLabel(content);
  t->addWidget(arm_label_);
  arm_combo_ = new QComboBox(content);
  arm_combo_->addItem("左臂", "left");
  arm_combo_->addItem("右臂", "right");
  t->addWidget(arm_combo_, 1);
  lang_button_ = new QToolButton(content);
  lang_button_->setObjectName("lang_toggle_button");
  lang_button_->setText("CN/EN");
  lang_button_->setCheckable(true);
  lang_button_->setFixedHeight(24);
  lang_button_->setMinimumWidth(48);
  lang_button_->setCursor(Qt::PointingHandCursor);
  lang_button_->setStyleSheet(QString::fromUtf8(kLangButtonQss));
  t->addWidget(lang_button_);
  auto *cfg = new QPushButton("⚙", content);
  cfg->setFixedWidth(34);
  settings_button_ = cfg;
  t->addWidget(cfg);
  r->addLayout(t);
  state_label_ = new QLabel(content);
  state_label_->setWordWrap(true);
  r->addWidget(state_label_);
  pose_group_ = new QGroupBox(content);
  auto *pl = new QVBoxLayout(pose_group_);
  pl->setContentsMargins(6, 8, 6, 6);
  pl->setSpacing(6);
  pose_list_ = new QListWidget(pose_group_);
  pose_list_->setMinimumHeight(130);
  pose_list_->setViewMode(QListView::IconMode);
  pose_list_->setMovement(QListView::Static);
  pose_list_->setResizeMode(QListView::Adjust);
  pose_list_->setWrapping(true);
  pose_list_->setGridSize(QSize(152, 44));
  pose_list_->setSpacing(4);
  pose_list_->setSelectionMode(QAbstractItemView::SingleSelection);
  pose_list_->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  pose_list_->setContextMenuPolicy(Qt::CustomContextMenu);
  pl->addWidget(pose_list_);
  auto *pr = new QGridLayout();
  pr->setSpacing(4);
  capture_button_ = new QPushButton(pose_group_);
  rename_button_ = new QPushButton(pose_group_);
  update_button_ = new QPushButton(pose_group_);
  delete_button_ = new QPushButton(pose_group_);
  move_button_ = new QPushButton(pose_group_);
  pr->addWidget(capture_button_, 0, 0, 1, 3);
  pr->addWidget(move_button_, 0, 3, 1, 3);
  pr->addWidget(rename_button_, 1, 0, 1, 2);
  pr->addWidget(update_button_, 1, 2, 1, 2);
  pr->addWidget(delete_button_, 1, 4, 1, 2);
  pl->addLayout(pr);
  r->addWidget(pose_group_, 2);
  flow_group_ = new QGroupBox(content);
  auto *fl = new QVBoxLayout(flow_group_);
  fl->setContentsMargins(6, 8, 6, 6);
  fl->setSpacing(6);
  step_table_ = new QTableWidget(0, 3, flow_group_);
  step_table_->setMinimumHeight(130);
  step_table_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
  step_table_->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
  step_table_->horizontalHeader()->setSectionResizeMode(2, QHeaderView::ResizeToContents);
  step_table_->setHorizontalScrollMode(QAbstractItemView::ScrollPerPixel);
  step_table_->setSelectionBehavior(QAbstractItemView::SelectRows);
  step_table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  fl->addWidget(step_table_);
  auto *er = new QGridLayout();
  er->setSpacing(4);
  add_move_button_ = new QPushButton(flow_group_);
  add_wait_button_ = new QPushButton(flow_group_);
  remove_step_button_ = new QPushButton(flow_group_);
  up_button_ = new QPushButton(flow_group_);
  down_button_ = new QPushButton(flow_group_);
  er->addWidget(add_move_button_, 0, 0, 1, 2);
  er->addWidget(add_wait_button_, 0, 2, 1, 2);
  er->addWidget(remove_step_button_, 0, 4, 1, 2);
  er->addWidget(up_button_, 1, 0, 1, 3);
  er->addWidget(down_button_, 1, 3, 1, 3);
  fl->addLayout(er);
  auto *rr = new QHBoxLayout();
  rr->setSpacing(4);
  repeat_label_ = new QLabel(flow_group_);
  rr->addWidget(repeat_label_);
  repeat_spin_ = new QSpinBox(flow_group_);
  repeat_spin_->setRange(1, 10000);
  rr->addWidget(repeat_spin_);
  run_button_ = new QPushButton(flow_group_);
  stop_button_ = new QPushButton(flow_group_);
  rr->addWidget(run_button_, 1);
  rr->addWidget(stop_button_, 1);
  fl->addLayout(rr);
  r->addWidget(flow_group_, 3);
  progress_ = new QProgressBar(content);
  progress_->hide();
  r->addWidget(progress_);
  export_button_ = new QPushButton(content);
  r->addWidget(export_button_);
  connect(export_button_, &QPushButton::clicked, this,
          &RepeatabilityPanel::exportLog);
  status_label_ = new QLabel(content);
  status_label_->setWordWrap(true);
  r->addWidget(status_label_);
  scroll->setWidget(content);
  outer->addWidget(scroll);
  state_timer_ = new QTimer(this);
  state_timer_->setInterval(100);
  wait_timer_ = new QTimer(this);
  wait_timer_->setSingleShot(true);
  connect(state_timer_, &QTimer::timeout, this,
          &RepeatabilityPanel::refreshState);
  connect(wait_timer_, &QTimer::timeout, this, [this] {
    ++step_index_;
    runNextStep();
  });
  connect(arm_combo_, qOverload<int>(&QComboBox::currentIndexChanged), this,
          [this] {
            updatePoseList();
            updateStepTable();
            saveData();
            updateUiState();
          });
  connect(lang_button_, &QToolButton::toggled, this, [this](bool checked) {
    if (english_ != checked) {
      english_ = checked;
      applyLanguage();
      Q_EMIT configChanged();
    }
  });
  connect(capture_button_, &QPushButton::clicked, this,
          &RepeatabilityPanel::capturePose);
  connect(update_button_, &QPushButton::clicked, this,
          &RepeatabilityPanel::updatePoseFromCurrent);
  connect(rename_button_, &QPushButton::clicked, this,
          &RepeatabilityPanel::renamePose);
  connect(delete_button_, &QPushButton::clicked, this,
          &RepeatabilityPanel::deletePose);
  connect(move_button_, &QPushButton::clicked, this,
          &RepeatabilityPanel::moveToSelected);
  connect(add_move_button_, &QPushButton::clicked, this, &RepeatabilityPanel::addMoveStep);
  connect(add_wait_button_, &QPushButton::clicked, this, &RepeatabilityPanel::addWaitStep);
  connect(remove_step_button_, &QPushButton::clicked, this, &RepeatabilityPanel::removeStep);
  connect(up_button_, &QPushButton::clicked, this, &RepeatabilityPanel::moveStepUp);
  connect(down_button_, &QPushButton::clicked, this, &RepeatabilityPanel::moveStepDown);
  connect(repeat_spin_, &QAbstractSpinBox::editingFinished, this,
          [this] { saveData(); });
  connect(run_button_, &QPushButton::clicked, this,
          &RepeatabilityPanel::runSequence);
  connect(stop_button_, &QPushButton::clicked, this,
          &RepeatabilityPanel::stopSequence);
  connect(cfg, &QPushButton::clicked, this, &RepeatabilityPanel::openSettings);
  connect(pose_list_, &QListWidget::customContextMenuRequested, this,
          [this](const QPoint &point) {
            if (busy_ || sequence_active_)
              return;
            auto *item = pose_list_->itemAt(point);
            if (!item)
              return;
            pose_list_->setCurrentItem(item);
            QMenu menu(this);
            menu.addAction(trUi("重命名", "Rename"), this, &RepeatabilityPanel::renamePose);
            menu.addAction(trUi("更新为当前实测姿态", "Update to Current Pose"), this,
                           &RepeatabilityPanel::updatePoseFromCurrent);
            menu.addAction(trUi("删除点位及引用步骤", "Delete Pose & Referenced Steps"), this,
                           &RepeatabilityPanel::deletePose);
            menu.exec(pose_list_->viewport()->mapToGlobal(point));
          });
  connect(pose_list_, &QListWidget::itemSelectionChanged, this,
          &RepeatabilityPanel::updateUiState);
  connect(step_table_, &QTableWidget::cellDoubleClicked, this,
          [this](int, int) { editStep(); });
  busy_controls_ = {cfg, update_button_, add_move_button_, add_wait_button_,
                    remove_step_button_, up_button_, down_button_,
                    repeat_spin_, pose_list_, export_button_};
  setStatusBilingual("未连接", "Disconnected", false);
  applyLanguage();
  updateUiState();
}

QString RepeatabilityPanel::selectedArmDisplayLabel() const {
  return selectedArmKey() == "left" ? trUi("左臂", "Left Arm")
                                    : trUi("右臂", "Right Arm");
}

void RepeatabilityPanel::applyLanguage() {
  if (arm_label_) arm_label_->setText(trUi("控制手臂：", "Arm:"));
  if (arm_combo_) {
    QSignalBlocker blocker(arm_combo_);
    arm_combo_->setItemText(0, trUi("左臂", "Left Arm"));
    arm_combo_->setItemText(1, trUi("右臂", "Right Arm"));
  }
  if (lang_button_) {
    lang_button_->setToolTip(trUi(
        "当前：中文（点击切换为英文）",
        "Current: English (Click for Chinese)"));
  }
  if (settings_button_) {
    settings_button_->setToolTip(trUi("运动参数设置", "Motion Settings"));
  }
  if (pose_group_) pose_group_->setTitle(trUi("点位", "Poses"));
  if (pose_list_) {
    pose_list_->setToolTip(trUi(
        "左键选择点位（可重命名/更新/删除）；点击下方“运动到点”执行；右键打开菜单",
        "Left-click to select a pose (rename/update/delete); click 'Move to Pose' to run; right-click for menu"));
  }
  if (capture_button_) capture_button_->setText(trUi("当前位置另存", "Save Current"));
  if (move_button_) move_button_->setText(trUi("运动到点", "Move to Pose"));
  if (rename_button_) rename_button_->setText(trUi("重命名", "Rename"));
  if (update_button_) update_button_->setText(trUi("更新姿态", "Update Pose"));
  if (delete_button_) delete_button_->setText(trUi("删除", "Delete"));
  if (flow_group_) {
    flow_group_->setTitle(trUi(
        "自动化流程（双击步骤编辑）",
        "Automation Sequence (Double-click to Edit)"));
  }
  if (step_table_) {
    step_table_->setHorizontalHeaderLabels({
        trUi("动作", "Action"),
        trUi("点位", "Pose"),
        trUi("时长(s)", "Duration (s)")});
  }
  if (add_move_button_) add_move_button_->setText(trUi("加点位", "Add Move"));
  if (add_wait_button_) add_wait_button_->setText(trUi("加等待", "Add Wait"));
  if (remove_step_button_) remove_step_button_->setText(trUi("删步骤", "Remove"));
  if (up_button_) up_button_->setText(trUi("上移", "Up"));
  if (down_button_) down_button_->setText(trUi("下移", "Down"));
  if (repeat_label_) repeat_label_->setText(trUi("重复次数", "Repeats"));
  if (run_button_) run_button_->setText(trUi("运行", "Run"));
  if (stop_button_) stop_button_->setText(trUi("停止", "Stop"));
  if (export_button_) export_button_->setText(trUi("导出实验 CSV…", "Export CSV…"));
  if (!node_) {
    setTextIfChanged(state_label_, trUi("等待 ROS", "Waiting for ROS"));
  } else {
    refreshState();
  }
  if (!last_status_zh_.isEmpty() || !last_status_en_.isEmpty()) {
    setStatus(trUi(last_status_zh_, last_status_en_), last_status_error_);
  }
  updatePoseList();
  updateStepTable();
  updateUiState();
}
RepeatabilityPanel::~RepeatabilityPanel() {
  closing_ = true;
  if (executor_)
    executor_->cancel();
  if (executor_thread_.joinable())
    executor_thread_.join();
  if (wait_timer_)
    wait_timer_->stop();
  if (active_client_ && goal_handle_) {
    try {
      active_client_->async_cancel_goal(goal_handle_);
    } catch (...) {
    }
  }
}
void RepeatabilityPanel::onInitialize() {
  if (!rclcpp::ok())
    rclcpp::init(0, nullptr);
  rclcpp::NodeOptions options;
  options.use_global_arguments(false);
  if (getDisplayContext()) {
    auto rviz_node = getDisplayContext()->getRosNodeAbstraction().lock();
    if (rviz_node) {
      options.context(
          rviz_node->get_raw_node()->get_node_base_interface()->get_context());
      bool sim = false;
      rviz_node->get_raw_node()->get_parameter("use_sim_time", sim);
      options.parameter_overrides({rclcpp::Parameter("use_sim_time", sim)});
    }
  }
  node_ =
      std::make_shared<rclcpp::Node>("openarmx_repeatability_panel", options);
  fake_only_test_ = qgetenv("OPENARMX_PANEL_FAKE_TEST") == "1";
  for(size_t arm=0;arm<2;++arm)guard_subs_[arm]=node_->create_subscription<openarmx_interfaces::msg::TorqueGuardStatus>(
    std::string("openarmx_")+(arm==0?"left":"right")+"_hardware_params/torque_guard_status",rclcpp::QoS(1).reliable().transient_local(),
    [this,arm](openarmx_interfaces::msg::TorqueGuardStatus::ConstSharedPtr m){if(!closing_)QMetaObject::invokeMethod(this,[this,arm,m](){processGuard(arm,*m);},Qt::QueuedConnection);});

  QPointer<RepeatabilityPanel> self(this);
  joint_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", rclcpp::SensorDataQoS().keep_last(1),
      [this, self](sensor_msgs::msg::JointState::ConstSharedPtr m) {
        if (closing_ || !self)
          return;
        bool post_now = false;
        {
          std::lock_guard<std::mutex> lock(pending_joint_mutex_);
          pending_joint_state_ = std::move(m);
          const auto now = std::chrono::steady_clock::now();
          if (!joint_gui_post_queued_ &&
              now - last_joint_gui_post_ >= std::chrono::milliseconds(25)) {
            joint_gui_post_queued_ = true;
            last_joint_gui_post_ = now;
            post_now = true;
          }
        }
        if (post_now) {
          QMetaObject::invokeMethod(
              self,
              [self] {
                if (self && !self->closing_)
                  self->flushPendingJointState();
              },
              Qt::QueuedConnection);
        }
      });
  description_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "robot_description", rclcpp::QoS(1).transient_local().reliable(),
      [this](std_msgs::msg::String::ConstSharedPtr m) {
        if (!closing_)
          QMetaObject::invokeMethod(
              this, [this, m] { processDescription(m->data); },
              Qt::QueuedConnection);
      });
  for (const auto &a : arms_)
    action_clients_.push_back(rclcpp_action::create_client<FollowAction>(
        node_, actionPath(a.controller).toStdString()));
  QString d =
      QStandardPaths::writableLocation(QStandardPaths::GenericConfigLocation) +
      "/openarmx/repeatability";
  QDir().mkpath(d);
  config_path_ = (d + "/repeatability_panel.yaml").toStdString();
  log_path_ = (d + "/repeatability_panel_log.csv").toStdString();
  loadData();
  updatePoseList();
  updateStepTable();
  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);
  executor_thread_ = std::thread([this] {
    while (!closing_ && rclcpp::ok()) {
      executor_->spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  });
  state_timer_->start();
  setStatusBilingual(
      "等待关节状态和 /robot_description。",
      "Waiting for /joint_states and /robot_description.",
      false);
}
void RepeatabilityPanel::flushPendingJointState() {
  sensor_msgs::msg::JointState::ConstSharedPtr m;
  {
    std::lock_guard<std::mutex> lock(pending_joint_mutex_);
    joint_gui_post_queued_ = false;
    m = std::move(pending_joint_state_);
  }
  if (m)
    processState(std::move(m));
}
void RepeatabilityPanel::processState(
    sensor_msgs::msg::JointState::ConstSharedPtr m) {
  latest_joint_state_ = m;
  last_joint_receipt_ = std::chrono::steady_clock::now();
  for (const auto &a : arms_) {
    std::vector<double> q;
    bool valid = true;
    for (int j = 1; j <= 7; ++j) {
      const std::string n = a.prefix + "joint" + std::to_string(j);
      auto it = std::find(m->name.begin(), m->name.end(), n);
      if (it == m->name.end()) {
        valid = false;
        break;
      }
      size_t k = (size_t)std::distance(m->name.begin(), it);
      if (k >= m->position.size() || !std::isfinite(m->position[k])) {
        valid = false;
        break;
      }
      q.push_back(m->position[k]);
    }
    if (!valid) {
      history_[a.prefix == "openarmx_left_" ? 0 : 1].clear();
      continue;
    }
    const size_t arm = a.prefix == "openarmx_left_" ? 0 : 1;
    auto &history = history_[arm];
    history.push_back({last_joint_receipt_, std::move(q)});
    while (history.size() > 1 &&
           std::chrono::duration<double>(last_joint_receipt_ - history[1].time)
                   .count() > settling_s_)
      history.pop_front();
  }
}
void RepeatabilityPanel::processDescription(const std::string &xml_text) {
  if (fake_only_test_) {
    tinyxml2::XMLDocument doc;
    bool valid = doc.Parse(xml_text.c_str()) == tinyxml2::XML_SUCCESS;
    auto *robot = doc.FirstChildElement("robot");
    int count = 0;
    for (auto *c = robot ? robot->FirstChildElement("ros2_control") : nullptr;
         c; c = c->NextSiblingElement("ros2_control")) {
      auto *hw = c->FirstChildElement("hardware");
      auto *plugin = hw ? hw->FirstChildElement("plugin") : nullptr;
      const std::string name =
          plugin && plugin->GetText() ? plugin->GetText() : "";
      valid &= name == "fake_components/GenericSystem" ||
               name == "mock_components/GenericSystem";
      ++count;
    }
    if (!valid || count != 2) {
      robot_description_ready_ = false;
      setStatusBilingual(
          "Fake 专项测试要求左右臂均为 GenericSystem",
          "Fake test mode requires GenericSystem for both arms", true);
      return;
    }
  }
  urdf::Model model;
  if (!model.initString(xml_text)) {
    robot_description_ready_ = false;
    joint_limits_.clear();
    setStatusBilingual(
        "无法解析 /robot_description，已禁止运动",
        "Failed to parse /robot_description; motion disabled", true);
    return;
  }
  joint_limits_.clear();
  joint_velocity_limits_.clear();
  robot_description_ready_ = false;
  size_t loaded_arms = 0;
  for (const auto &a : arms_) {
    size_t arm_joints_found = 0;
    for (int j = 1; j <= 7; ++j) {
      if (model.getJoint(a.prefix + "joint" + std::to_string(j)))
        ++arm_joints_found;
    }
    if (arm_joints_found == 0) {
      // Allow standalone single-arm URDFs (only left or only right present).
      continue;
    }
    for (int j = 1; j <= 7; ++j) {
      std::string n = a.prefix + "joint" + std::to_string(j);
      auto joint = model.getJoint(n);
      if (!joint) {
        robot_description_ready_ = false;
        joint_limits_.clear();
        joint_velocity_limits_.clear();
        setStatusBilingual(
            QString("URDF 缺少关节 %1，已禁止运动").arg(QString::fromStdString(n)),
            QString("URDF missing joint %1; motion disabled").arg(QString::fromStdString(n)),
            true);
        return;
      }
      if (!joint->limits || !std::isfinite(joint->limits->velocity) ||
          joint->limits->velocity <= 0) {
        joint_limits_.clear();
        joint_velocity_limits_.clear();
        setStatusBilingual("URDF 缺少关节速度限值", "URDF missing joint velocity limits", true);
        return;
      }
      joint_velocity_limits_[n] = joint->limits->velocity;
      if (joint->type != urdf::Joint::CONTINUOUS) {
        double lo = joint->limits->lower, hi = joint->limits->upper;
        if (joint->safety) {
          lo = std::max(lo, joint->safety->soft_lower_limit);
          hi = std::min(hi, joint->safety->soft_upper_limit);
        }
        if (!std::isfinite(lo) || !std::isfinite(hi) || lo > hi) {
          joint_limits_.clear();
          joint_velocity_limits_.clear();
          setStatusBilingual("URDF 关节限位无效", "Invalid URDF joint limits", true);
          return;
        }
        joint_limits_[n] = {lo, hi};
      }
    }
    ++loaded_arms;
  }
  if (loaded_arms == 0) {
    setStatusBilingual(
        "URDF 未包含任何 OpenArmX 手臂关节，已禁止运动",
        "URDF contains no OpenArmX arm joints; motion disabled", true);
    return;
  }
  robot_description_ready_ = true;
  updatePoseList();
  setStatusBilingual(
      "机器人模型已加载；执行前仍须确认路径安全",
      "Robot model loaded; verify path safety before executing", false);
}
const RepeatabilityPanel::ArmConfig &RepeatabilityPanel::selectedArm() const {
  return arms_.at((size_t)arm_combo_->currentIndex());
}
std::string RepeatabilityPanel::selectedArmKey() const {
  return arm_combo_->currentData().toString().toStdString();
}
void RepeatabilityPanel::loadData() {
  if (!QFile::exists(QString::fromStdString(config_path_)))
    return;
  try {
    auto y = YAML::LoadFile(config_path_);
    if (y["version"].as<int>() != 1)
      throw std::runtime_error("version");
    const double duration = y["default_duration_s"].as<double>(5);
    const double timeout = y["state_timeout_s"].as<double>(1.0);
    const double vel = y["velocity_limit"].as<double>(1.0);
    const double acc = y["acceleration_limit"].as<double>(1.0);
    const double settle = y["settling_s"].as<double>(.5);
    const int repeat = y["repeat_count"].as<int>(1);
    if (!std::isfinite(vel) || vel < .001 || vel > 3 || !std::isfinite(acc) ||
        acc < .001 || acc > 10 || !std::isfinite(settle) || settle < .1 ||
        settle > 5 || repeat < 1 || repeat > 10000)
      throw std::runtime_error("invalid motion settings");
    if (!std::isfinite(duration) || duration < .1 || duration > 600 ||
        !std::isfinite(timeout) || timeout < .1 || timeout > 10)
      throw std::runtime_error("invalid settings");
    std::vector<Pose> lp, rp;
    std::vector<Step> ls, rs;
    for (const std::string k : {"left", "right"}) {
      auto &ps = k == "left" ? lp : rp;
      auto &ss = k == "left" ? ls : rs;
      auto a = y["arms"][k];
      if (!a)
        continue;
      if (a["poses"])
        for (const auto p : a["poses"]) {
          Pose x{p["name"].as<std::string>(),
                 p["positions"].as<std::vector<double>>()};
          if (x.positions.size() == 7 &&
              std::all_of(x.positions.begin(), x.positions.end(),
                          [](double v) { return std::isfinite(v); })) {
            if (x.name.empty() ||
                std::any_of(ps.begin(), ps.end(),
                            [&](const Pose &p) { return p.name == x.name; }))
              throw std::runtime_error("duplicate/empty pose name");
            ps.push_back(x);
          } else
            throw std::runtime_error("invalid joint vector");
        }
      if (a["steps"])
        for (const auto s : a["steps"]) {
          if (s["type"].as<std::string>() != "wait" &&
              s["type"].as<std::string>() != "move")
            throw std::runtime_error("unknown step type");
          Step x{s["type"].as<std::string>() == "wait",
                 s["pose"].as<std::string>(""), s["duration_s"].as<double>(1)};
          if (x.duration_s >= .1 && x.duration_s <= 600 &&
              std::isfinite(x.duration_s) &&
              (x.wait || std::any_of(ps.begin(), ps.end(), [&](const Pose &p) {
                 return p.name == x.pose_name;
               })))
            ss.push_back(x);
          else
            throw std::runtime_error("invalid step");
        }
    }
    left_poses_ = std::move(lp);
    right_poses_ = std::move(rp);
    left_steps_ = std::move(ls);
    right_steps_ = std::move(rs);
    default_duration_s_ = duration;
    state_timeout_s_ = timeout;
    velocity_limit_ = vel;
    acceleration_limit_ = acc;
    settling_s_ = settle;
    {
      QSignalBlocker blocker(repeat_spin_);
      repeat_spin_->setValue(repeat);
    }
  } catch (const std::exception &e) {
    setStatusBilingual(
        QString("配置读取失败：%1").arg(e.what()),
        QString("Failed to load config: %1").arg(e.what()), true);
  }
}
void RepeatabilityPanel::saveData() const {
  if (config_path_.empty())
    return;
  YAML::Emitter y;
  y << YAML::BeginMap << YAML::Key << "velocity_limit" << YAML::Value
    << velocity_limit_ << YAML::Key << "acceleration_limit" << YAML::Value
    << acceleration_limit_ << YAML::Key << "settling_s" << YAML::Value
    << settling_s_ << YAML::Key << "repeat_count" << YAML::Value
    << repeat_spin_->value() << YAML::Key << "version" << YAML::Value << 1
    << YAML::Key << "default_duration_s" << YAML::Value << default_duration_s_
    << YAML::Key << "state_timeout_s" << YAML::Value << state_timeout_s_
    << YAML::Key << "arms" << YAML::Value << YAML::BeginMap;
  for (const std::string k : {"left", "right"}) {
    const auto &ps = k == "left" ? left_poses_ : right_poses_;
    const auto &ss = k == "left" ? left_steps_ : right_steps_;
    y << YAML::Key << k << YAML::Value << YAML::BeginMap << YAML::Key << "poses"
      << YAML::Value << YAML::BeginSeq;
    for (auto &p : ps)
      y << YAML::BeginMap << YAML::Key << "name" << YAML::Value << p.name
        << YAML::Key << "positions" << YAML::Value << YAML::Flow << p.positions
        << YAML::EndMap;
    y << YAML::EndSeq << YAML::Key << "steps" << YAML::Value << YAML::BeginSeq;
    for (auto &s : ss)
      y << YAML::BeginMap << YAML::Key << "type" << YAML::Value
        << (s.wait ? "wait" : "move") << YAML::Key << "pose" << YAML::Value
        << s.pose_name << YAML::Key << "duration_s" << YAML::Value
        << s.duration_s << YAML::EndMap;
    y << YAML::EndSeq << YAML::EndMap;
  }
  y << YAML::EndMap << YAML::EndMap;
  QSaveFile f(QString::fromStdString(config_path_));
  if (!f.open(QIODevice::WriteOnly) || f.write(y.c_str()) < 0 || !f.commit())
    const_cast<RepeatabilityPanel *>(this)->setStatusBilingual(
        "配置写入失败", "Failed to save config", true);
}
bool RepeatabilityPanel::stateFresh(QString *r) const {
  if (!latest_joint_state_) {
    if (r)
      *r = trUi("尚未收到 /joint_states", "Waiting for /joint_states");
    return false;
  }
  double age = std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                             last_joint_receipt_)
                   .count();
  if (age > state_timeout_s_) {
    if (r)
      *r = trUi("joint_states 超时 %1s", "joint_states timed out (%1s)").arg(age, 0, 'f', 2);
    return false;
  }
  if (node_) {
    const double source_age =
        (node_->now() - rclcpp::Time(latest_joint_state_->header.stamp,
                                     node_->get_clock()->get_clock_type()))
            .seconds();
    if (source_age > state_timeout_s_ || source_age < -.1) {
      if (r)
        *r = trUi("关节状态源时间过时/异常：%1 秒", "Stale/invalid joint_states timestamp: %1 s").arg(source_age);
      return false;
    }
  }
  return true;
}
bool RepeatabilityPanel::currentPositions(std::vector<double> &q,
                                          QString *r) const {
  q.clear();
  if (!stateFresh(r))
    return false;
  std::vector<double> candidate;
  for (int j = 1; j <= 7; ++j) {
    std::string n = selectedArm().prefix + "joint" + std::to_string(j);
    auto it = std::find(latest_joint_state_->name.begin(),
                        latest_joint_state_->name.end(), n);
    if (it == latest_joint_state_->name.end() ||
        std::count(latest_joint_state_->name.begin(),
                   latest_joint_state_->name.end(), n) != 1) {
      if (r)
        *r = trUi("缺少或重复关节 %1", "Missing or duplicate joint %1").arg(QString::fromStdString(n));
      return false;
    }
    size_t i = (size_t)std::distance(latest_joint_state_->name.begin(), it);
    if (i >= latest_joint_state_->position.size() ||
        !std::isfinite(latest_joint_state_->position[i])) {
      if (r)
        *r = trUi("关节位置无效", "Invalid joint position");
      return false;
    }
    candidate.push_back(latest_joint_state_->position[i]);
  }
  q = std::move(candidate);
  return true;
}
bool RepeatabilityPanel::stateStationary(QString *reason) const {
  if (!stateFresh(reason))
    return false;
  const auto &history = history_[arm_combo_->currentIndex()];
  if (history.size() < 2 ||
      std::chrono::duration<double>(history.back().time - history.front().time)
              .count() < settling_s_ * .95) {
    if (reason)
      *reason = trUi("等待本臂静止 %1 秒", "Waiting for arm to settle (%1 s)").arg(settling_s_);
    return false;
  }
  for (size_t j = 0; j < 7; ++j) {
    double lo = history.front().q[j], hi = lo;
    for (const auto &sample : history) {
      lo = std::min(lo, sample.q[j]);
      hi = std::max(hi, sample.q[j]);
    }
    if (hi - lo > 0.000872664626) {
      if (reason)
        *reason = trUi("本臂静止窗口位置变化超过 0.05°", "Arm moved > 0.05° during settling window");
      return false;
    }
  }
  return true;
}
bool RepeatabilityPanel::poseValid(const Pose &p, QString *reason) const {
  if (!robot_description_ready_) {
    if (reason)
      *reason = trUi("等待机器人模型", "Waiting for robot model");
    return false;
  }
  if (p.positions.size() != 7) {
    if (reason)
      *reason = trUi("需要 7 个关节位置", "Requires 7 joint positions");
    return false;
  }
  for (size_t i = 0; i < 7; ++i) {
    const auto n = selectedArm().prefix + "joint" + std::to_string(i + 1);
    const double value = p.positions[i];
    auto lim = joint_limits_.find(n);
    if (!std::isfinite(value) ||
        (lim != joint_limits_.end() &&
         (value < lim->second.first || value > lim->second.second))) {
      if (reason)
        *reason = trUi("J%1 非有限数值或超出 URDF 限位", "J%1 non-finite or out of URDF limits").arg(i + 1);
      return false;
    }
  }
  return true;
}
void RepeatabilityPanel::capturePose() {
  if (busy_ || sequence_active_)
    return;
  std::vector<double> q;
  QString w;
  if (busy_ || !stateStationary(&w) || !currentPositions(q, &w)) {
    setStatus(w, true);
    return;
  }
  auto &v = selectedArmKey() == "left" ? left_poses_ : right_poses_;
  bool ok = false;
  QString n =
      QInputDialog::getText(this, trUi("记录点位", "Save Pose"),
                            trUi("名称：", "Name:"), QLineEdit::Normal,
                            QString("P%1").arg(v.size() + 1), &ok)
          .trimmed();
  if (!ok || n.isEmpty())
    return;
  if (std::any_of(v.begin(), v.end(), [&](const Pose &p) {
        return QString::fromStdString(p.name) == n;
      })) {
    setStatusBilingual("名称已存在", "Name already exists", true);
    return;
  }
  if (!stateStationary(&w) || !currentPositions(q, &w)) {
    setStatus(w, true);
    return;
  }
  v.push_back({n.toStdString(), q});
  saveData();
  updatePoseList();
  setStatusBilingual("已记录点位", "Pose saved");
}
void RepeatabilityPanel::updatePoseFromCurrent() {
  if (busy_ || sequence_active_)
    return;
  int i = pose_list_->currentRow();
  if (i < 0) {
    setStatusBilingual("请先选择一个点位", "Select a pose first", true);
    return;
  }
  std::vector<double> q;
  QString w;
  if (!currentPositions(q, &w)) {
    setStatus(w, true);
    return;
  }
  if (QMessageBox::question(this, trUi("更新点位", "Update Pose"),
                            trUi("用当前位置覆盖所选点位？", "Overwrite selected pose with current position?")) !=
      QMessageBox::Yes)
    return;
  auto &v = selectedArmKey() == "left" ? left_poses_ : right_poses_;
  if (!stateStationary(&w) || !currentPositions(q, &w)) {
    setStatus(w, true);
    return;
  }
  v.at((size_t)i).positions = q;
  saveData();
  updatePoseList();
  pose_list_->setCurrentRow(i);
}
void RepeatabilityPanel::renamePose() {
  if (busy_ || sequence_active_)
    return;
  int i = pose_list_->currentRow();
  if (i < 0)
    return;
  auto &v = selectedArmKey() == "left" ? left_poses_ : right_poses_;
  bool ok = false;
  QString n = QInputDialog::getText(this, trUi("重命名", "Rename"),
                                    trUi("名称：", "Name:"), QLineEdit::Normal,
                                    QString::fromStdString(v[i].name), &ok)
                  .trimmed();
  if (!ok || n.isEmpty())
    return;
  if (std::any_of(v.begin(), v.end(), [&](const Pose &p) {
        return p.name == n.toStdString() && p.name != v[i].name;
      })) {
    setStatusBilingual("名称已存在", "Name already exists", true);
    return;
  }
  auto old = v[i].name;
  v[i].name = n.toStdString();
  auto &s = selectedArmKey() == "left" ? left_steps_ : right_steps_;
  for (auto &x : s)
    if (x.pose_name == old)
      x.pose_name = v[i].name;
  saveData();
  updatePoseList();
  updateStepTable();
}
void RepeatabilityPanel::deletePose() {
  if (busy_ || sequence_active_)
    return;
  int i = pose_list_->currentRow();
  if (i < 0)
    return;
  auto &v = selectedArmKey() == "left" ? left_poses_ : right_poses_;
  auto n = v[i].name;
  if (QMessageBox::question(
          this, trUi("删除", "Delete"),
          trUi("删除点位 %1？", "Delete pose %1?").arg(QString::fromStdString(n))) !=
      QMessageBox::Yes)
    return;
  v.erase(v.begin() + i);
  auto &s = selectedArmKey() == "left" ? left_steps_ : right_steps_;
  s.erase(std::remove_if(s.begin(), s.end(),
                         [&](const Step &x) { return x.pose_name == n; }),
          s.end());
  saveData();
  updatePoseList();
  updateStepTable();
}
void RepeatabilityPanel::updatePoseList() {
  pose_list_->clear();
  const auto &v = selectedArmKey() == "left" ? left_poses_ : right_poses_;
  for (const auto &p : v) {
    auto *i = new QListWidgetItem(pose_list_);
    auto *b = new QPushButton(pose_list_);
    b->setText(b->fontMetrics().elidedText(QString::fromStdString(p.name),
                                         Qt::ElideRight, 128));
    b->setCheckable(true);
    b->setFixedSize(144, 36);
    QString css =
        "QPushButton { padding: 4px 6px; border: 1px solid #cbd5e1; border-radius: 4px; background-color: #f8fafc; }"
        "QPushButton:hover { background-color: #e2e8f0; border-color: #94a3b8; }"
        "QPushButton:pressed { background-color: #cbd5e1; }"
        "QPushButton:checked { background-color:#d9ebff; border:2px solid #1976d2; font-weight: bold; }"
        "QPushButton:disabled { background-color: #e5e7eb; color: #9ca3af; border-color: #d1d5db; }";
    QString t = QString::fromStdString(p.name) + "\n";
    for (size_t j = 0; j < p.positions.size(); ++j)
      t += QString("J%1=%2° ").arg(j + 1).arg(p.positions[j] * kDeg, 0, 'f', 2);
    QString invalid;
    const bool valid_pose = poseValid(p, &invalid);
    if (!valid_pose) {
      t += trUi("\n不可执行：", "\nNot executable: ") + invalid;
      css += "QPushButton { color:#b00020; }";
    }
    b->setStyleSheet(css);
    b->setProperty("pose_valid", valid_pose);
    b->setToolTip(t);
    i->setSizeHint(QSize(144, 36));
    b->setContextMenuPolicy(Qt::CustomContextMenu);
    connect(b, &QPushButton::customContextMenuRequested, this,
            [this, b](const QPoint &point) {
              const auto viewport_point = b->mapTo(pose_list_->viewport(), point);
              emit pose_list_->customContextMenuRequested(viewport_point);
            });
    connect(b, &QPushButton::pressed, this,
            [this, i] { pose_list_->setCurrentItem(i); });
    connect(b, &QPushButton::clicked, this, [this, i] {
      pose_list_->setCurrentItem(i);
      updateUiState();
    });
    pose_list_->setItemWidget(i, b);
  }
  updateUiState();
}
void RepeatabilityPanel::moveToSelected() {
  if (busy_ || sequence_active_)
    return;
  int i = pose_list_->currentRow();
  if (i >= 0) {
    const auto &v = selectedArmKey() == "left" ? left_poses_ : right_poses_;
    sendPose(v.at((size_t)i), default_duration_s_, false);
  }
}
void RepeatabilityPanel::addMoveStep() {
  if (busy_ || sequence_active_)
    return;
  const auto &v = selectedArmKey() == "left" ? left_poses_ : right_poses_;
  if (v.empty())
    return;
  QStringList ns;
  for (auto &p : v)
    ns << QString::fromStdString(p.name);
  bool ok = false;
  QString n =
      QInputDialog::getItem(this, trUi("点位运动", "Move Step"),
                            trUi("点位：", "Pose:"), ns, 0, false, &ok);
  if (!ok)
    return;
  double d = QInputDialog::getDouble(this, trUi("运动时间", "Move Duration"),
                                     trUi("秒：", "Seconds:"),
                                     default_duration_s_, .1, 600, 2, &ok);
  if (ok) {
    auto &s = selectedArmKey() == "left" ? left_steps_ : right_steps_;
    s.push_back({false, n.toStdString(), d});
    saveData();
    updateStepTable();
  }
}
void RepeatabilityPanel::addWaitStep() {
  if (busy_ || sequence_active_)
    return;
  bool ok = false;
  double d = QInputDialog::getDouble(this, trUi("等待", "Wait Step"),
                                     trUi("秒：", "Seconds:"), 1, .1, 600, 2, &ok);
  if (ok) {
    auto &s = selectedArmKey() == "left" ? left_steps_ : right_steps_;
    s.push_back({true, "", d});
    saveData();
    updateStepTable();
  }
}
void RepeatabilityPanel::editStep() {
  if (busy_ || sequence_active_)
    return;
  auto &v = selectedArmKey() == "left" ? left_steps_ : right_steps_;
  int i = step_table_->currentRow();
  if (i < 0 || i >= (int)v.size() || busy_)
    return;
  auto x = v[(size_t)i];
  bool ok = false;
  if (!x.wait) {
    const auto &ps = selectedArmKey() == "left" ? left_poses_ : right_poses_;
    QStringList ns;
    for (const auto &p : ps)
      ns << QString::fromStdString(p.name);
    int c = ns.indexOf(QString::fromStdString(x.pose_name));
    QString n = QInputDialog::getItem(this, trUi("编辑步骤", "Edit Step"),
                                      trUi("目标点位：", "Target Pose:"), ns,
                                      std::max(0, c), false, &ok);
    if (!ok)
      return;
    x.pose_name = n.toStdString();
  }
  double d = QInputDialog::getDouble(
      this, trUi("编辑步骤", "Edit Step"),
      x.wait ? trUi("等待时长 (s)：", "Wait duration (s):")
             : trUi("运动时长 (s)：", "Move duration (s):"),
      x.duration_s, .1, 600, 2, &ok);
  if (ok) {
    x.duration_s = d;
    v[(size_t)i] = x;
    saveData();
    updateStepTable();
    step_table_->selectRow(i);
  }
}
void RepeatabilityPanel::removeStep() {
  if (busy_ || sequence_active_)
    return;
  auto &v = selectedArmKey() == "left" ? left_steps_ : right_steps_;
  int i = step_table_->currentRow();
  if (i >= 0) {
    v.erase(v.begin() + i);
    saveData();
    updateStepTable();
  }
}
void RepeatabilityPanel::moveStepUp() {
  if (busy_ || sequence_active_)
    return;
  auto &v = selectedArmKey() == "left" ? left_steps_ : right_steps_;
  int i = step_table_->currentRow();
  if (i > 0) {
    std::swap(v[i], v[i - 1]);
    saveData();
    updateStepTable();
    step_table_->selectRow(i - 1);
  }
}
void RepeatabilityPanel::moveStepDown() {
  if (busy_ || sequence_active_)
    return;
  auto &v = selectedArmKey() == "left" ? left_steps_ : right_steps_;
  int i = step_table_->currentRow();
  if (i >= 0 && i + 1 < (int)v.size()) {
    std::swap(v[i], v[i + 1]);
    saveData();
    updateStepTable();
    step_table_->selectRow(i + 1);
  }
}
void RepeatabilityPanel::updateStepTable() {
  const auto &v = selectedArmKey() == "left" ? left_steps_ : right_steps_;
  step_table_->setRowCount((int)v.size());
  for (size_t i = 0; i < v.size(); ++i) {
    step_table_->setItem((int)i, 0,
                         new QTableWidgetItem(v[i].wait ? trUi("等待", "Wait")
                                                        : trUi("运动", "Move")));
    step_table_->setItem(
        (int)i, 1,
        new QTableWidgetItem(
            v[i].wait ? "—" : QString::fromStdString(v[i].pose_name)));
    step_table_->setItem(
        (int)i, 2,
        new QTableWidgetItem(QString::number(v[i].duration_s, 'f', 2)));
  }
  updateUiState();
}
bool RepeatabilityPanel::guardBlocksMotion(size_t arm) const {
  return guard_seen_[arm] && guard_enabled_[arm] &&
         (guard_blocked_[arm] ||
          std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                        guard_receipt_[arm]).count() > .5);
}
bool RepeatabilityPanel::enforceGuard(size_t arm, bool event_changed) {
  if (!event_changed && !guardBlocksMotion(arm))
    return false;
  if ((busy_ || sequence_active_) && !cancel_requested_)
    stopSequence();
  setStatusBilingual(
      "扭矩保护/状态断流：流程已中止；解除后需要重新启动。",
      "Torque guard / status lost: sequence aborted; restart after clearing.",
      true);
  return true;
}
void RepeatabilityPanel::processGuard(
    size_t arm, const openarmx_interfaces::msg::TorqueGuardStatus &status) {
  // Latest-value delivery can omit intermediate STOPPING/HOLD messages.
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
  // Observe every delivered event on the UI thread. A following READY must not
  // erase a stop before the 100 ms refresh timer has had a chance to run.
  const size_t motion_arm = (busy_ || sequence_active_) && active_arm_index_ >= 0
                               ? static_cast<size_t>(active_arm_index_)
                               : (selectedArmKey() == "left" ? 0 : 1);
  if (arm == motion_arm)
    enforceGuard(arm, event_changed);
  updateUiState();
}
void RepeatabilityPanel::runSequence() {
  const size_t arm=selectedArmKey()=="left"?0:1;
  if(guardBlocksMotion(arm)){
    setStatusBilingual(
        "扭矩保护/状态断流：不能启动流程",
        "Torque guard / status lost: cannot start sequence", true);
    return;
  }
  auto &v = selectedArmKey() == "left" ? left_steps_ : right_steps_;
  std::vector<double> q;
  QString w;
  if (settle_timer_pending_)
    return;
  if (busy_ || sequence_active_ || v.empty() || !stateStationary(&w) ||
      !currentPositions(q, &w)) {
    if (v.empty())
      setStatusBilingual("流程为空", "Sequence is empty", true);
    else
      setStatus(w, true);
    return;
  }
  if (!action_clients_[arm_combo_->currentIndex()]->action_server_is_ready()) {
    setStatusBilingual("CSP JTC action 未就绪", "CSP JTC action server not ready", true);
    return;
  }
  const auto guard_generation = guard_generation_[arm];
  if (QMessageBox::question(
          this, trUi("运行", "Run Sequence"),
          trUi("确认手臂静止、路径安全且 MoveIt 空闲？",
               "Confirm arm is stationary, path is clear, and MoveIt is idle?")) !=
      QMessageBox::Yes)
    return;
  if (guardBlocksMotion(arm) || guard_generation != guard_generation_[arm]) {
    setStatusBilingual(
        "确认期间触发保护，请在解除后重新启动。",
        "Protection triggered during confirmation; restart after clearing.", true);
    return;
  }
  active_steps_ = v;
  active_poses_ = selectedArmKey() == "left" ? left_poses_ : right_poses_;
  active_repeat_count_ = repeat_spin_->value();
  active_arm_index_ = arm_combo_->currentIndex();
  run_id_ = QUuid::createUuid().toString(QUuid::WithoutBraces);
  progress_->setRange(0, static_cast<int>(active_steps_.size()) *
                             active_repeat_count_);
  progress_->setValue(0);
  progress_->show();
  sequence_active_ = true;
  setStatusBilingual("流程启动…", "Starting sequence…");
  cancel_requested_ = false;
  step_index_ = 0;
  repetition_index_ = 0;
  runNextStep();
  updateUiState();
}
void RepeatabilityPanel::runNextStep() {
  if (!sequence_active_ || cancel_requested_)
    return;
  if (enforceGuard(active_arm_index_ >= 0 ? static_cast<size_t>(active_arm_index_)
                                        : (selectedArmKey() == "left" ? 0 : 1)))
    return;
  const auto &v = active_steps_;
  if (step_index_ >= v.size()) {
    if (++repetition_index_ >= active_repeat_count_) {
      finishSequence(true, trUi("流程完成", "Sequence completed"));
      return;
    }
    step_index_ = 0;
  }
  progress_->setValue(repetition_index_ * static_cast<int>(v.size()) +
                      step_index_);
  step_table_->selectRow(step_index_);
  const auto &s = v[step_index_];
  if (s.wait) {
    setStatusBilingual(
        QString("第 %1/%2 轮，第 %3/%4 步：等待 %5 秒")
            .arg(repetition_index_ + 1)
            .arg(active_repeat_count_)
            .arg(step_index_ + 1)
            .arg(v.size())
            .arg(s.duration_s),
        QString("Cycle %1/%2, Step %3/%4: Waiting %5 s")
            .arg(repetition_index_ + 1)
            .arg(active_repeat_count_)
            .arg(step_index_ + 1)
            .arg(v.size())
            .arg(s.duration_s));
    wait_timer_->start((int)(s.duration_s * 1000));
    return;
  }
  const auto &p = active_poses_;
  auto it = std::find_if(p.begin(), p.end(),
                         [&](const Pose &x) { return x.name == s.pose_name; });
  if (it == p.end()) {
    finishSequence(false, trUi("点位引用无效", "Invalid pose reference"));
    return;
  }
  sendPose(*it, s.duration_s, true);
}
void RepeatabilityPanel::sendPose(const Pose &p, double d, bool seq) {
  const size_t guard_arm=selectedArmKey()=="left"?0:1;
  if(guardBlocksMotion(guard_arm)){
    if(sequence_active_)
      finishSequence(false, trUi("扭矩保护，拒绝回放", "Torque guard active; playback rejected"));
    else
      setStatusBilingual("扭矩保护，拒绝新运动", "Torque guard active; motion rejected", true);
    return;
  }

  if (busy_ || (settle_timer_pending_ && !seq) || (sequence_active_ && !seq) ||
      !node_)
    return;
  if (!robot_description_ready_) {
    setStatusBilingual(
        "尚未取得有效 /robot_description，拒绝发送轨迹",
        "No valid /robot_description received; trajectory rejected", true);
    if (seq)
      finishSequence(false, "robot description unavailable");
    return;
  }
  std::vector<double> q;
  QString w;
  if (!currentPositions(q, &w)) {
    setStatus(w, true);
    if (seq)
      finishSequence(false, w);
    return;
  }
  if (p.positions.size() != 7 ||
      !std::all_of(p.positions.begin(), p.positions.end(),
                   [](double x) { return std::isfinite(x); }) ||
      !std::isfinite(d) || d < 0.1 || d > 600) {
    if (seq)
      finishSequence(false, trUi(
          "目标必须包含 7 个有限关节位置，时间应在 0.1–600 秒内",
          "Target requires 7 finite joint positions and duration within 0.1–600 s"));
    else
      setStatusBilingual("目标或运动时间无效", "Invalid target or move duration", true);
    return;
  }
  for (size_t i = 0; i < p.positions.size(); ++i) {
    std::string joint = selectedArm().prefix + "joint" + std::to_string(i + 1);
    auto lim = joint_limits_.find(joint);
    if (lim != joint_limits_.end() && (p.positions[i] < lim->second.first ||
                                       p.positions[i] > lim->second.second)) {
      QString e = trUi("目标 %1 超出 URDF 限位", "Target %1 exceeds URDF limits")
                      .arg(QString::fromStdString(joint));
      setStatus(e, true);
      if (seq)
        finishSequence(false, e);
      return;
    }
  }
  auto c = action_clients_.at((size_t)arm_combo_->currentIndex());
  if (!c->action_server_is_ready()) {
    setStatusBilingual("CSP JTC action 未就绪", "CSP JTC action server not ready", true);
    if (seq)
      finishSequence(false, "action unavailable");
    return;
  }
  if (!stateStationary(&w)) {
    setStatus(w, true);
    if (seq)
      finishSequence(false, w);
    return;
  }
  const auto guard_generation = guard_generation_[guard_arm];
  if (!seq && QMessageBox::question(
                  this, trUi("执行点位", "Execute Pose"),
                  trUi("确认手臂静止、路径安全且 MoveIt 空闲？",
                       "Confirm arm is stationary, path is clear, and MoveIt is idle?")) !=
                  QMessageBox::Yes)
    return;
  // Modal confirmation runs Qt callbacks; check protection again afterwards.
  if (guardBlocksMotion(guard_arm) ||
      guard_generation != guard_generation_[guard_arm]) {
    if (seq)
      finishSequence(false, trUi("扭矩保护，拒绝回放", "Torque guard active; playback rejected"));
    else
      setStatusBilingual("扭矩保护，拒绝新运动", "Torque guard active; motion rejected", true);
    return;
  }
  if (!stateStationary(&w) || !currentPositions(q, &w)) {
    if (seq)
      finishSequence(false, w);
    else
      setStatus(w, true);
    return;
  }
  for (size_t i = 0; i < 7; ++i) {
    const auto n = selectedArm().prefix + "joint" + std::to_string(i + 1);
    auto vel_it = joint_velocity_limits_.find(n);
    if (vel_it == joint_velocity_limits_.end()) {
      const QString e = trUi("当前 URDF 不包含所选手臂关节 %1",
                             "Current URDF does not contain arm joint %1")
                            .arg(QString::fromStdString(n));
      if (seq)
        finishSequence(false, e);
      else
        setStatus(e, true);
      return;
    }
    const double delta = std::abs(p.positions[i] - q[i]);
    const double vmax = std::min(velocity_limit_, vel_it->second);
    const double required =
        std::max(1.875 * delta / vmax,
                 std::sqrt(5.773502692 * delta / acceleration_limit_));
    if (d + 1e-6 < required) {
      const QString e = trUi(
          "J%1 的五次插值超出轨迹速度/加速度上限，时长至少 %2 秒",
          "J%1 quintic profile exceeds velocity/acceleration limit (min %2 s)")
              .arg(i + 1)
              .arg(required, 0, 'f', 2);
      if (seq)
        finishSequence(false, e);
      else
        setStatus(e, true);
      return;
    }
  }
  if (!seq)
    run_id_ = QUuid::createUuid().toString(QUuid::WithoutBraces);
  start_stamp_ = QDateTime::currentDateTimeUtc().toString(Qt::ISODateWithMs);
  active_duration_s_ = d;
  active_arm_index_ = arm_combo_->currentIndex();
  active_client_ = c;
  goal_handle_.reset();
  goal_pending_ = true;
  active_start_time_ = std::chrono::steady_clock::now();
  active_pose_ = p;
  active_goal_is_sequence_ = seq;
  busy_ = true;
  setStatusBilingual(
      QString("正在提交 %1 的轨迹…").arg(QString::fromStdString(p.name)),
      QString("Sending trajectory for %1…").arg(QString::fromStdString(p.name)));
  cancel_requested_ = false;
  FollowAction::Goal g;
  for (int j = 1; j <= 7; ++j)
    g.trajectory.joint_names.push_back(selectedArm().prefix + "joint" +
                                       std::to_string(j));
  g.trajectory.header.stamp = rclcpp::Time(0, 0, node_->get_clock()->get_clock_type());
  trajectory_msgs::msg::JointTrajectoryPoint a, b;
  a.positions = q;
  b.positions = p.positions;
  a.velocities.assign(7, 0);
  b.velocities.assign(7, 0);
  a.accelerations.assign(7, 0);
  b.accelerations.assign(7, 0);
  a.time_from_start = rclcpp::Duration::from_seconds(0);
  b.time_from_start = rclcpp::Duration::from_seconds(d);
  g.trajectory.points = {a, b};
  g.goal_time_tolerance = rclcpp::Duration::from_seconds(1);
  rclcpp_action::Client<FollowAction>::SendGoalOptions o;
  const QPointer<RepeatabilityPanel> guard(this);
  o.goal_response_callback = [this, c, guard](GoalHandle::SharedPtr h) {
    if (closing_) {
      if (h)
        c->async_cancel_goal(h);
      return;
    }
    QMetaObject::invokeMethod(
        this,
        [guard, c, h] {
          if (guard)
            guard->handleGoalResponse(h);
          else if (h)
            c->async_cancel_goal(h);
        },
        Qt::QueuedConnection);
  };
  o.result_callback = [this, guard](const GoalHandle::WrappedResult &r) {
    if (!closing_)
      QMetaObject::invokeMethod(
          this,
          [guard, r] {
            if (guard)
              guard->handleResult(r);
          },
          Qt::QueuedConnection);
  };
  c->async_send_goal(g, o);
  updateUiState();
}
void RepeatabilityPanel::handleGoalResponse(GoalHandle::SharedPtr h) {
  goal_pending_ = false;
  if (!h) {
    busy_ = false;
    if (active_goal_is_sequence_ || cancel_requested_)
      finishSequence(false, cancel_requested_
                                ? trUi("流程停止：JTC 未接受目标", "Stopped: JTC rejected goal")
                                : trUi("JTC 拒绝 goal", "JTC rejected goal"));
    else
      setStatusBilingual("JTC 拒绝 goal", "JTC rejected goal", true);
    updateUiState();
    return;
  }
  goal_handle_ = h;
  if (guardBlocksMotion(active_arm_index_ >= 0
                            ? static_cast<size_t>(active_arm_index_)
                            : (selectedArmKey() == "left" ? 0 : 1)))
    cancel_requested_ = true;
  if (cancel_requested_) {
    active_client_->async_cancel_goal(h);
    setStatusBilingual("停止请求已发送给 JTC，等待取消结果…",
                       "Cancel sent to JTC, waiting for confirmation…");
  } else {
    if (active_goal_is_sequence_) {
      setStatusBilingual(
          QString("第 %1/%2 轮，第 %3/%4 步：%5 执行中…")
              .arg(repetition_index_ + 1)
              .arg(active_repeat_count_)
              .arg(step_index_ + 1)
              .arg(active_steps_.size())
              .arg(QString::fromStdString(active_pose_.name)),
          QString("Cycle %1/%2, Step %3/%4: %5 executing…")
              .arg(repetition_index_ + 1)
              .arg(active_repeat_count_)
              .arg(step_index_ + 1)
              .arg(active_steps_.size())
              .arg(QString::fromStdString(active_pose_.name)));
    } else {
      setStatusBilingual("执行中…", "Executing…");
    }
  }
}
void RepeatabilityPanel::handleResult(const GoalHandle::WrappedResult &r) {
  // Recheck freshness here too: a result can arrive before the UI timer notices
  // status loss, including during the final step of a sequence.
  if (guardBlocksMotion(active_arm_index_ >= 0
                            ? static_cast<size_t>(active_arm_index_)
                            : (selectedArmKey() == "left" ? 0 : 1)))
    cancel_requested_ = true;
  ++completed_motions_;
  busy_ = false;
  goal_handle_.reset();
  bool ok = !cancel_requested_ &&
            r.code == rclcpp_action::ResultCode::SUCCEEDED && r.result &&
            r.result->error_code == FollowAction::Result::SUCCESSFUL;
  std::vector<double> a;
  currentPositions(a, nullptr);
  appendLog(active_pose_, a,
            ok ? "succeeded"
               : (r.code == rclcpp_action::ResultCode::CANCELED ? "canceled"
                  : cancel_requested_ ? "interrupted" : "failed"));
  if (cancel_requested_) {
    finishSequence(false, trUi("流程停止", "Sequence stopped"));
    return;
  }
  if (!ok) {
    QString e = r.result ? QString::fromStdString(r.result->error_string)
                         : trUi("无结果", "No result");
    if (active_goal_is_sequence_)
      finishSequence(false, e);
    else
      setStatus(e, true);
    updateUiState();
    return;
  }
  if (active_goal_is_sequence_) {
    ++step_index_;
    settle_timer_pending_ = true;
    QTimer::singleShot(static_cast<int>(settling_s_ * 1000 + 150), this,
                       [this] {
                         settle_timer_pending_ = false;
                         runNextStep();
                       });
  } else
    setStatusBilingual("运动完成", "Motion complete");
  updateUiState();
}
void RepeatabilityPanel::stopSequence() {
  if (!sequence_active_ && !busy_)
    return;
  cancel_requested_ = true;
  wait_timer_->stop();
  if (goal_handle_ && active_client_) {
    try {
      active_client_->async_cancel_goal(goal_handle_);
      setStatusBilingual("正在取消本面板的当前轨迹…", "Canceling active trajectory…");
    } catch (const std::exception &e) {
      setStatusBilingual(
          QString("取消失败：%1").arg(e.what()),
          QString("Cancel failed: %1").arg(e.what()), true);
    }
  } else if (goal_pending_) {
    setStatusBilingual(
        "等待 JTC 应答后立即取消；不会发送后续步骤…",
        "Waiting for JTC response to cancel; no further steps will be sent…");
  } else {
    finishSequence(false, trUi("流程已停止", "Sequence stopped"));
  }
}
void RepeatabilityPanel::finishSequence(bool ok, const QString &m) {
  sequence_active_ = false;
  busy_ = false;
  goal_pending_ = false;
  wait_timer_->stop();
  cancel_requested_ = false;
  goal_handle_.reset();
  if (ok)
    progress_->setValue(progress_->maximum());
  setStatus(m, !ok);
  updateUiState();
}
void RepeatabilityPanel::appendLog(const Pose &p, const std::vector<double> &a,
                                   const QString &r) {
  bool ex = QFile::exists(QString::fromStdString(log_path_));
  std::ofstream f(log_path_, std::ios::app);
  if (!f) {
    setStatusBilingual(
        "实验 CSV 无法写入：" + QString::fromStdString(log_path_),
        "Failed to write CSV log: " + QString::fromStdString(log_path_), true);
    return;
  }
  if (!ex)
    f << "start_utc,end_utc,run_id,cycle,step,duration_s,arm,pose,result,"
         "target_rad,actual_rad,error_rad\n";
  auto pack = [](const std::vector<double> &v) {
    QString s;
    for (size_t i = 0; i < v.size(); ++i) {
      if (i)
        s += ";";
      s += QString::number(v[i], 'g', 12);
    }
    return s;
  };
  std::vector<double> e;
  if (a.size() == p.positions.size())
    for (size_t i = 0; i < a.size(); ++i)
      e.push_back(a[i] - p.positions[i]);
  f << csvq(start_stamp_).toStdString() << ","
    << csvq(QDateTime::currentDateTimeUtc().toString(Qt::ISODateWithMs))
           .toStdString()
    << "," << csvq(run_id_).toStdString() << ","
    << (active_goal_is_sequence_ ? repetition_index_ + 1 : 1) << ","
    << (active_goal_is_sequence_ ? step_index_ + 1 : 1) << ","
    << active_duration_s_ << ","
    << csvq(QString::fromStdString(active_arm_index_ == 0 ? "left" : "right"))
           .toStdString()
    << "," << csvq(QString::fromStdString(p.name)).toStdString() << ","
    << csvq(r).toStdString() << "," << csvq(pack(p.positions)).toStdString()
    << "," << csvq(pack(a)).toStdString() << "," << csvq(pack(e)).toStdString()
    << "\n";
}
void RepeatabilityPanel::exportLog() {
  if (busy_ || sequence_active_)
    return;
  const auto path = QFileDialog::getSaveFileName(
      this, trUi("导出实验记录", "Export Experiment CSV"),
      QDir::homePath() + "/repeatability.csv", "CSV (*.csv)");
  if (path.isEmpty())
    return;
  QFile input(QString::fromStdString(log_path_));
  QSaveFile output(path);
  if (!input.open(QIODevice::ReadOnly) || !output.open(QIODevice::WriteOnly) ||
      output.write(input.readAll()) < 0 || !output.commit()) {
    setStatusBilingual("CSV 导出失败", "CSV export failed", true);
    return;
  }
  setStatusBilingual("已导出 CSV：" + path, "Exported CSV: " + path);
}
void RepeatabilityPanel::openSettings() {
  if (busy_ || sequence_active_)
    return;
  QDialog d(this);
  d.setWindowTitle(trUi("运动参数设置", "Motion Settings"));
  auto *f = new QFormLayout(&d);
  auto *x = new QDoubleSpinBox(&d);
  x->setRange(.1, 600);
  x->setValue(default_duration_s_);
  auto *t = new QDoubleSpinBox(&d);
  t->setRange(.1, 10);
  t->setValue(state_timeout_s_);
  f->addRow(trUi("默认运动时间(s)", "Default Move Duration (s)"), x);
  f->addRow(trUi("状态超时(s)", "State Timeout (s)"), t);
  auto *vel = new QDoubleSpinBox(&d);
  vel->setRange(.001, 3);
  vel->setDecimals(3);
  vel->setValue(velocity_limit_);
  auto *acc = new QDoubleSpinBox(&d);
  acc->setRange(.001, 10);
  acc->setDecimals(3);
  acc->setValue(acceleration_limit_);
  auto *settle = new QDoubleSpinBox(&d);
  settle->setRange(.1, 5);
  settle->setValue(settling_s_);
  f->addRow(trUi("轨迹速度上限(rad/s，须不高于 CSP 限速)",
                 "Velocity Limit (rad/s, <= CSP limit)"), vel);
  f->addRow(trUi("轨迹加速度上限(rad/s²)", "Acceleration Limit (rad/s²)"), acc);
  f->addRow(trUi("运动后静止窗口(s)", "Post-Move Settling Window (s)"), settle);
  auto *b =
      new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &d);
  if (auto *ok_btn = b->button(QDialogButtonBox::Ok))
    ok_btn->setText(trUi("确定", "OK"));
  if (auto *cancel_btn = b->button(QDialogButtonBox::Cancel))
    cancel_btn->setText(trUi("取消", "Cancel"));
  f->addRow(b);
  connect(b, &QDialogButtonBox::accepted, &d, &QDialog::accept);
  connect(b, &QDialogButtonBox::rejected, &d, &QDialog::reject);
  if (d.exec() == QDialog::Accepted) {
    velocity_limit_ = vel->value();
    acceleration_limit_ = acc->value();
    settling_s_ = settle->value();
    default_duration_s_ = x->value();
    state_timeout_s_ = t->value();
    saveData();
    updateUiState();
  }
}
void RepeatabilityPanel::refreshState() {
  flushPendingJointState();
  const size_t guard_arm=selectedArmKey()=="left"?0:1;
  enforceGuard(guard_arm);

  if (!node_)
    return;
  std::vector<double> q;
  QString w;
  if (currentPositions(q, &w)) {
    QString s = selectedArmDisplayLabel() + trUi("：", ": ");
    for (size_t i = 0; i < q.size(); ++i)
      s += QString("J%1=%2° ").arg(i + 1).arg(q[i] * kDeg, 0, 'f', 2);
    setTextIfChanged(state_label_, s);
  } else
    setTextIfChanged(state_label_, w);
  if (busy_ && !cancel_requested_ &&
      (!currentPositions(q) || !robot_description_ready_ ||
       !active_client_->action_server_is_ready() ||
       std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                     active_start_time_)
               .count() > active_duration_s_ + 5)) {
    stopSequence();
    setStatusBilingual(
        "状态或执行超时，已请求取消；等待 JTC 终态确认",
        "State or execution timed out; cancel requested, waiting for JTC", true);
  }
  updateUiState();
}
void RepeatabilityPanel::updateUiState() {
  if (!arm_combo_)
    return;
  bool free = !busy_ && !sequence_active_ && !settle_timer_pending_,
       sel = pose_list_ && pose_list_->currentRow() >= 0;
  const size_t arm = selectedArmKey() == "left" ? 0 : 1;
  const bool motion_allowed = !guardBlocksMotion(arm);
  QString stationary_reason;
  const bool stationary = stateStationary(&stationary_reason);
  std::vector<double> measured;
  const bool valid_state = currentPositions(measured);

  arm_combo_->setEnabled(free);
  rename_button_->setEnabled(free && sel);
  delete_button_->setEnabled(free && sel);
  const auto &poses = selectedArmKey() == "left" ? left_poses_ : right_poses_;
  const bool selected_pose_valid =
      sel && pose_list_->currentRow() < static_cast<int>(poses.size()) &&
      poseValid(poses[pose_list_->currentRow()]);
  const bool can_move = free && motion_allowed && selected_pose_valid && stationary;
  move_button_->setEnabled(can_move);
  if (!sel) {
    move_button_->setToolTip(trUi("请先在上方选择一个点位", "Select a pose above first"));
  } else if (!motion_allowed) {
    move_button_->setToolTip(trUi("扭矩保护或状态断流，禁止启动运动",
                                  "Torque guard active or status lost; motion disabled"));
  } else if (!selected_pose_valid) {
    move_button_->setToolTip(trUi("所选点位尚未通过 URDF 关节限位校验",
                                  "Selected pose failed URDF joint limit check"));
  } else if (!stationary) {
    move_button_->setToolTip(stationary_reason.isEmpty()
                                 ? trUi("等待关节状态静止", "Waiting for joints to settle")
                                 : stationary_reason);
  } else {
    move_button_->setToolTip(trUi("将机械臂运动到当前选中的点位",
                                  "Move arm to the selected pose"));
  }

  run_button_->setEnabled(free && motion_allowed && step_table_->rowCount() > 0 &&
                          stationary && robot_description_ready_);
  capture_button_->setEnabled(free && valid_state && stationary);
  stop_button_->setEnabled(sequence_active_ || busy_);
  for (auto *control : busy_controls_)
    control->setEnabled(free);
  for (int row = 0; row < pose_list_->count(); ++row) {
    auto *button = qobject_cast<QPushButton *>(
        pose_list_->itemWidget(pose_list_->item(row)));
    if (!button)
      continue;
    button->setChecked(row == pose_list_->currentRow());
    // Always allow selecting pose items when idle so rename/delete work even offline.
    button->setEnabled(free);
  }
  step_table_->setEnabled(free);
}
void RepeatabilityPanel::setStatus(const QString &s, bool e) {
  setTextIfChanged(status_label_, s);
  setStyleSheetIfChanged(status_label_, e ? "QLabel{color:#b00020}"
                                          : "QLabel{color:#1b5e20}");
}
void RepeatabilityPanel::setStatusBilingual(const QString &zh, const QString &en, bool e) {
  last_status_zh_ = zh;
  last_status_en_ = en;
  last_status_error_ = e;
  setStatus(trUi(zh, en), e);
}
void RepeatabilityPanel::load(const rviz_common::Config &c) {
  rviz_common::Panel::load(c);
  QString a;
  if (c.mapGetString("selected_arm", &a))
    arm_combo_->setCurrentIndex(a == "right" ? 1 : 0);
  float f = 0;
  if (c.mapGetFloat("default_duration_s", &f) && f > 0)
    default_duration_s_ = f;
  if (c.mapGetFloat("state_timeout_s", &f) && f > 0)
    state_timeout_s_ = f;
  int n = 1;
  if (c.mapGetInt("repeat_count", &n) && n > 0)
    repeat_spin_->setValue(n);
  QString language;
  if (c.mapGetString("language", &language)) {
    english_ = (language == "en");
    if (lang_button_) {
      QSignalBlocker blocker(lang_button_);
      lang_button_->setChecked(english_);
    }
    applyLanguage();
  }
}
void RepeatabilityPanel::save(rviz_common::Config c) const {
  rviz_common::Panel::save(c);
  c.mapSetValue("selected_arm", QString::fromStdString(selectedArmKey()));
  c.mapSetValue("default_duration_s", default_duration_s_);
  c.mapSetValue("state_timeout_s", state_timeout_s_);
  c.mapSetValue("repeat_count", repeat_spin_->value());
  c.mapSetValue("language", english_ ? "en" : "zh");
}
std::vector<double>
RepeatabilityPanel::buildPositionVector(const std::vector<double> &s,
                                        const std::vector<double> &t) {
  if (s.size() != 7 || t.size() != 7 ||
      !std::all_of(s.begin(), s.end(),
                   [](double x) { return std::isfinite(x); }) ||
      !std::all_of(t.begin(), t.end(),
                   [](double x) { return std::isfinite(x); }))
    throw std::invalid_argument("invalid joint vector");
  return t;
}
} // namespace openarmx_repeatability_panel
#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(openarmx_repeatability_panel::RepeatabilityPanel,
                       rviz_common::Panel)
