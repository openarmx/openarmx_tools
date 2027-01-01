#include "openarmx_motor_load_panel/motor_load_panel.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <utility>
#include <regex>

#include <QDialogButtonBox>
#include <QFormLayout>
#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QMessageBox>
#include <QPainter>
#include <QPen>
#include <QPointer>
#include <QRegularExpression>
#include <QScrollArea>
#include <QScrollBar>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QStringList>
#include <QVBoxLayout>
#include <vector>
#include <pluginlib/class_list_macros.hpp>

namespace openarmx_motor_load_panel {
namespace {

constexpr std::array<double, 8> kRatedTorque = {40.0, 40.0, 20.0, 20.0, 5.0, 5.0, 5.0, 5.0};
constexpr std::array<double, 8> kPeakTorque = {120.0, 120.0, 60.0, 60.0, 14.0, 14.0, 14.0, 14.0};
constexpr std::array<const char *, 8> kNames = {"J1", "J2", "J3", "J4", "J5", "J6", "J7", "夹爪"};
constexpr std::size_t kLeftOffset = 0;
constexpr std::size_t kRightOffset = 8;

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

constexpr const char * kRecoverButtonQss =
  "QPushButton { padding: 3px 6px; border: 1px solid #f59e0b; border-radius: 4px; "
  "background-color: #fffbeb; color: #92400e; font-weight: bold; }"
  "QPushButton:hover { background-color: #fef3c7; border-color: #d97706; }"
  "QPushButton:pressed { background-color: #fde68a; border-color: #b45309; }"
  "QPushButton:disabled { background-color: #e5e7eb; color: #9ca3af; border-color: #d1d5db; font-weight: normal; }";

constexpr const char * kRearmButtonQss =
  "QPushButton { padding: 6px 10px; border: 1px solid #15803d; border-radius: 4px; "
  "background-color: #16a34a; color: white; font-weight: bold; }"
  "QPushButton:hover { background-color: #15803d; }"
  "QPushButton:pressed { background-color: #166534; }"
  "QPushButton:disabled { background-color: #e5e7eb; color: #9ca3af; border-color: #d1d5db; font-weight: normal; }";

void setStyleSheetIfChanged(QWidget * widget, const QString & css)
{
  if (widget && widget->styleSheet() != css) {
    widget->setStyleSheet(css);
  }
}

void setTextIfChanged(QLabel * label, const QString & text)
{
  if (label && label->text() != text) {
    label->setText(text);
  }
}

QString formatTorque(double value)
{
  if (!std::isfinite(value)) {
    return QStringLiteral("--");
  }
  return QStringLiteral("%1 N·m").arg(value, 0, 'f', 2);
}

QString formatPercent(double value, double peak)
{
  if (!std::isfinite(value) || peak <= 0.0) {
    return QStringLiteral("--");
  }
  return QStringLiteral("%1%").arg(100.0 * std::abs(value) / peak, 0, 'f', 0);
}

QString formatTemperature(double value)
{
  if (!std::isfinite(value)) {
    return QStringLiteral("--");
  }
  return QStringLiteral("%1 °C").arg(value, 0, 'f', 1);
}

bool hasPrefix(const std::string & value, const std::string & prefix)
{
  return value.size() >= prefix.size() && value.compare(0, prefix.size(), prefix) == 0;
}

std::string hardwarePrefixForTopic(
  const std::string & topic, const std::string & node_ns, const char * default_node)
{
  const auto slash = topic.rfind('/');
  if (slash != std::string::npos && slash > 0) {
    return topic.substr(0, slash + 1);
  }
  std::string ns = node_ns;
  while (!ns.empty() && ns.back() == '/') {
    ns.pop_back();
  }
  if (ns.empty()) {
    return std::string("/") + default_node + "/";
  }
  if (ns.front() != '/') {
    ns = "/" + ns;
  }
  return ns + "/" + default_node + "/";
}

std::string gripperPrefixForArmPrefix(const std::string & arm_prefix, bool left)
{
  std::string trimmed = arm_prefix;
  while (!trimmed.empty() && trimmed.back() == '/') {
    trimmed.pop_back();
  }
  const auto slash = trimmed.rfind('/');
  const std::string ns_prefix =
    (slash != std::string::npos) ? trimmed.substr(0, slash + 1) : "/";
  return ns_prefix +
    (left ? "openarmx_left_gripper_hardware_params/" : "openarmx_right_gripper_hardware_params/");
}

QString decodeFaultMask(uint32_t mask, bool english)
{
  if (mask == 0) {
    return english ? QStringLiteral("No active fault") : QStringLiteral("无活动故障");
  }
  struct BitName { unsigned bit; const char * zh; const char * en; };
  constexpr BitName bits[] = {
    {16, "A相电流过流", "Phase-A overcurrent"},
    {14, "堵转/过载保护", "Stall/overload protection"},
    {9, "位置初始化故障", "Position init fault"},
    {8, "硬件识别故障", "Hardware ID fault"},
    {7, "编码器未标定", "Encoder uncalibrated"},
    {5, "C相电流过流", "Phase-C overcurrent"},
    {4, "B相电流过流", "Phase-B overcurrent"},
    {3, "过压", "Overvoltage"},
    {2, "欠压", "Undervoltage"},
    {1, "驱动芯片故障", "Driver IC fault"},
    {0, "电机过温", "Motor overtemp"}
  };
  QStringList names;
  for (const auto & item : bits) {
    if (mask & (1u << item.bit)) {
      names << QString::fromUtf8(english ? item.en : item.zh);
    }
  }
  if (names.isEmpty()) {
    return english ? QStringLiteral("Undefined bit") : QStringLiteral("未定义位");
  }
  return names.join(english ? QStringLiteral(", ") : QStringLiteral("、"));
}

}  // namespace

TorqueBar::TorqueBar(QWidget * parent)
: QWidget(parent)
{
  setMinimumWidth(68);
  setMinimumHeight(28);
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  setToolTip(QStringLiteral("当前扭矩 / 峰值扭矩；白线为额定连续负载"));
}

void TorqueBar::setEnglish(bool english)
{
  if (english_ != english) {
    english_ = english;
    setToolTip(english_
      ? QStringLiteral("Current torque / peak torque; white line = continuous rated load")
      : QStringLiteral("当前扭矩 / 峰值扭矩；白线为额定连续负载"));
    update();
  }
}

void TorqueBar::setTorque(double torque, double rated, double peak, bool valid, bool stale)
{
  const double next_rated = std::max(1.0, rated);
  const double next_peak = std::max(next_rated, peak);
  const bool next_valid = valid && std::isfinite(torque);
  const double next_observed = next_valid ? std::max(peak_observed_, std::abs(torque)) : peak_observed_;
  const bool changed = (valid_ != next_valid) || (stale_ != stale) ||
    (next_valid && std::abs(torque_ - torque) > 1e-4) ||
    (std::abs(rated_ - next_rated) > 1e-4) ||
    (std::abs(peak_ - next_peak) > 1e-4) ||
    (std::abs(peak_observed_ - next_observed) > 1e-4);
  torque_ = torque;
  rated_ = next_rated;
  peak_ = next_peak;
  valid_ = next_valid;
  stale_ = stale;
  peak_observed_ = next_observed;
  if (changed) {
    update();
  }
}

void TorqueBar::resetPeak()
{
  peak_observed_ = valid_ ? std::abs(torque_) : 0.0;
  update();
}

void TorqueBar::paintEvent(QPaintEvent * /*event*/)
{
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing, true);
  const QRectF rect = QRectF(1.0, 5.0, width() - 2.0, height() - 10.0);
  painter.setPen(Qt::NoPen);
  painter.setBrush(QColor(QStringLiteral("#1f2937")));
  painter.drawRoundedRect(rect, 5.0, 5.0);

  if (!valid_ || stale_) {
    painter.setPen(QColor(QStringLiteral("#9ca3af")));
    painter.setFont(QFont(QStringLiteral("Sans"), 9));
    painter.drawText(
      rect, Qt::AlignCenter,
      stale_
        ? (english_ ? QStringLiteral("Waiting...") : QStringLiteral("等待扭矩数据"))
        : (english_ ? QStringLiteral("N/A") : QStringLiteral("无效")));
    return;
  }

  const double fraction = std::clamp(std::abs(torque_) / peak_, 0.0, 1.0);
  const double rated_fraction = std::clamp(rated_ / peak_, 0.0, 1.0);
  QRectF fill = rect;
  fill.setWidth(rect.width() * fraction);
  QColor fill_color;
  if (std::abs(torque_) <= rated_) {
    fill_color = QColor(QStringLiteral("#22c55e"));
  } else if (std::abs(torque_) <= 0.85 * peak_) {
    fill_color = QColor(QStringLiteral("#f59e0b"));
  } else {
    fill_color = QColor(QStringLiteral("#ef4444"));
  }
  painter.setBrush(fill_color);
  painter.drawRoundedRect(fill, 5.0, 5.0);

  const double rated_x = rect.left() + rect.width() * rated_fraction;
  painter.setPen(QPen(QColor(QStringLiteral("#f8fafc")), 2.0));
  painter.drawLine(QPointF(rated_x, rect.top() - 2.0), QPointF(rated_x, rect.bottom() + 2.0));
  painter.setPen(QColor(QStringLiteral("#f8fafc")));
  painter.setFont(QFont(QStringLiteral("Sans"), 9, QFont::Bold));
  const QString text = QStringLiteral("%1 / %2 N·m")
    .arg(std::abs(torque_), 0, 'f', 2).arg(peak_, 0, 'f', 0);
  painter.drawText(rect.adjusted(7.0, 0.0, -7.0, 0.0), Qt::AlignVCenter | Qt::AlignLeft, text);
}

MotorLoadPanel::MotorLoadPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  torque_.fill(0.0);
  torque_valid_.fill(false);
  temperature_.fill(std::numeric_limits<double>::quiet_NaN());
  temperature_valid_.fill(false);
  telemetry_valid_.fill(false);
  temperature_telemetry_valid_.fill(false);
  motor_patterns_.fill(-1);
  motor_feedback_age_ms_.fill(-1);
  setMinimumWidth(260);
  setupUi();
}

MotorLoadPanel::~MotorLoadPanel()
{
  if (spin_timer_) {
    spin_timer_->stop();
  }
  if (ui_timer_) {
    ui_timer_->stop();
  }
  if (health_coalesce_timer_) {
    health_coalesce_timer_->stop();
  }
  if (executor_ && node_ && rclcpp::ok()) {
    executor_->remove_node(node_);
  }
  executor_.reset();
  node_.reset();
}

void MotorLoadPanel::setupUi()
{
  setStyleSheet(QString::fromUtf8(kPanelButtonQss));

  auto * root = new QVBoxLayout(this);
  root->setContentsMargins(8, 8, 8, 8);
  root->setSpacing(6);

  auto * title_row = new QHBoxLayout();
  title_label_ = new QLabel(this);
  title_label_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
  title_row->addWidget(title_label_);
  lang_button_ = new QToolButton(this);
  lang_button_->setObjectName(QStringLiteral("lang_toggle_button"));
  lang_button_->setText(QStringLiteral("CN/EN"));
  lang_button_->setCheckable(true);
  lang_button_->setFixedHeight(24);
  lang_button_->setMinimumWidth(48);
  lang_button_->setCursor(Qt::PointingHandCursor);
  lang_button_->setStyleSheet(QString::fromUtf8(kLangButtonQss));
  title_row->addWidget(lang_button_);
  settings_button_ = new QToolButton(this);
  settings_button_->setText(QStringLiteral("⚙"));
  settings_button_->setAutoRaise(true);
  settings_button_->setFixedSize(28, 26);
  title_row->addWidget(settings_button_);
  root->addLayout(title_row);

  topics_dialog_ = new QDialog(this);
  topics_dialog_->setModal(true);
  topics_dialog_->setMinimumWidth(430);
  auto * dialog_layout = new QVBoxLayout(topics_dialog_);
  topics_group_ = new QGroupBox(topics_dialog_);
  auto * form = new QFormLayout(topics_group_);
  joint_topic_edit_ = new QLineEdit(QString::fromStdString(joint_topic_), topics_group_);
  left_motor_topic_edit_ = new QLineEdit(QString::fromStdString(left_motor_topic_), topics_group_);
  right_motor_topic_edit_ = new QLineEdit(QString::fromStdString(right_motor_topic_), topics_group_);
  left_temperature_topic_edit_ = new QLineEdit(QString::fromStdString(left_temperature_topic_), topics_group_);
  right_temperature_topic_edit_ = new QLineEdit(QString::fromStdString(right_temperature_topic_), topics_group_);
  for (std::size_t i = 0; i < 5; ++i) {
    topics_form_labels_[i] = new QLabel(topics_group_);
  }
  form->addRow(topics_form_labels_[0], joint_topic_edit_);
  form->addRow(topics_form_labels_[1], left_motor_topic_edit_);
  form->addRow(topics_form_labels_[2], right_motor_topic_edit_);
  form->addRow(topics_form_labels_[3], left_temperature_topic_edit_);
  form->addRow(topics_form_labels_[4], right_temperature_topic_edit_);
  // Fault topics are fixed hardware telemetry endpoints.  They are shown in
  // the panel but intentionally not editable here to avoid hiding a safety
  // alert by pointing the monitor at an arbitrary topic.
  dialog_layout->addWidget(topics_group_);
  auto * dialog_buttons = new QDialogButtonBox(
    QDialogButtonBox::Ok | QDialogButtonBox::Cancel, topics_dialog_);
  topics_ok_button_ = dialog_buttons->button(QDialogButtonBox::Ok);
  topics_cancel_button_ = dialog_buttons->button(QDialogButtonBox::Cancel);
  dialog_layout->addWidget(dialog_buttons);

  status_label_ = new QLabel(this);
  status_label_->setWordWrap(true);
  status_label_->setStyleSheet(
    "QLabel { color: #374151; background: #f3f4f6; padding: 6px; border-radius: 4px; }");
  root->addWidget(status_label_);
  for (size_t arm=0; arm<2; ++arm) {
    pause_labels_[arm]=new QLabel(this);
    pause_labels_[arm]->setObjectName(arm==0 ? "faultPauseL" : "faultPauseR");
    pause_labels_[arm]->setWordWrap(true);
    pause_labels_[arm]->setVisible(false);
    root->addWidget(pause_labels_[arm]);
  }
  for(size_t arm=0;arm<2;++arm){
    guard_labels_[arm]=new QLabel(this);
    guard_labels_[arm]->setObjectName(arm==0?"torqueGuardL":"torqueGuardR");guard_labels_[arm]->setWordWrap(true);
    root->addWidget(guard_labels_[arm]);
  }

  legend_label_ = new QLabel(this);
  legend_label_->setStyleSheet(QStringLiteral("color: #4b5563;"));
  legend_label_->setWordWrap(true);
  root->addWidget(legend_label_);

  auto make_group = [this](bool left) {
      const std::size_t arm_idx = left ? 0 : 1;
      auto * group = new QGroupBox(this);
      arm_groups_[arm_idx] = group;
      auto * layout = new QGridLayout(group);
      layout->setColumnStretch(1, 1);
      layout->setColumnMinimumWidth(0, 38);
      layout->setColumnMinimumWidth(2, 68);
      layout->setColumnMinimumWidth(3, 58);
      layout->setColumnMinimumWidth(4, 62);
      layout->setColumnMinimumWidth(6, 58);
      for (std::size_t c = 0; c < 7; ++c) {
        table_headers_[arm_idx][c] = new QLabel(group);
        layout->addWidget(table_headers_[arm_idx][c], 0, static_cast<int>(c));
      }
      auto & bars = left ? left_bars_ : right_bars_;
      auto & values = left ? left_value_labels_ : right_value_labels_;
      auto & temperatures = left ? left_temperature_labels_ : right_temperature_labels_;
      for (std::size_t i = 0; i < kMotorCount; ++i) {
        const int row = static_cast<int>(i + 1);
        auto * name = new QLabel(QString::fromUtf8(kNames[i]), group);
        name->setAlignment(Qt::AlignCenter);
        if (i == 7) {
          gripper_name_labels_[arm_idx] = name;
        }
        auto * bar = new TorqueBar(group);
        bars[i] = bar;
        auto * value = new QLabel(QStringLiteral("--"), group);
        value->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        value->setMinimumWidth(64);
        values[i] = value;
        auto * temperature = new QLabel(QStringLiteral("--"), group);
        temperature->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        temperature->setMinimumWidth(54);
        temperatures[i] = temperature;
        auto * observed = new QLabel(QStringLiteral("--"), group);
        observed->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        observed->setObjectName(QStringLiteral("observedPeak%1%2").arg(left ? "L" : "R").arg(i));
        const std::size_t row_index = (left ? 0 : 8) + i;
        observed_peak_labels_[row_index] = observed;
        layout->addWidget(name, row, 0);
        layout->addWidget(bar, row, 1);
        layout->addWidget(value, row, 2);
        layout->addWidget(temperature, row, 3);
        layout->addWidget(observed, row, 4);
        auto * health = new QLabel(QStringLiteral("未知"), group);
        health->setObjectName(QStringLiteral("motorHealth%1%2").arg(left ? "L" : "R").arg(i+1));
        motor_health_labels_[row_index]=health;
        layout->addWidget(health,row,5);
        auto * recover = new QPushButton(QStringLiteral("重启"), group);
        recover->setObjectName(QStringLiteral("recoverMotor%1%2").arg(left ? "L" : "R").arg(i + 1));
        recover->setStyleSheet(QString::fromUtf8(kRecoverButtonQss));
        recover->setEnabled(false);
        recover_buttons_[row_index] = recover;
        connect(recover, &QPushButton::clicked, this, [this, left, i]() {
          recoverMotor(left, i);
        });
        layout->addWidget(recover, row, 6);
        motor_row_widgets_[row_index] = {{name, bar, value, temperature, observed, health, recover}};
      }
      auto * source = new QLabel(group);
      source->setStyleSheet(QStringLiteral("color: #6b7280;"));
      if (left) {
        left_source_label_ = source;
        left_fault_label_ = new QLabel(group);
        left_fault_label_->setObjectName("faultStatusL");
        left_fault_label_->setWordWrap(true);
        left_fault_label_->setStyleSheet(QStringLiteral("color: #92400e;"));
      } else {
        right_source_label_ = source;
        right_fault_label_ = new QLabel(group);
        right_fault_label_->setObjectName("faultStatusR");
        right_fault_label_->setWordWrap(true);
        right_fault_label_->setStyleSheet(QStringLiteral("color: #92400e;"));
      }
      layout->addWidget(source, static_cast<int>(kMotorCount + 1), 0, 1, 2);
      layout->addWidget(left ? left_fault_label_ : right_fault_label_,
        static_cast<int>(kMotorCount + 2), 0, 1, 6);
      auto * summary=new QLabel(group);
      summary->setWordWrap(true);
      summary->setObjectName(left ? "healthSummaryL" : "healthSummaryR");
      health_summary_labels_[left ? 0 : 1]=summary;
      layout->addWidget(summary,static_cast<int>(kMotorCount+3),0,1,6);
      auto * ctrl_status = new QLabel(group);
      ctrl_status->setWordWrap(true);
      ctrl_status->setObjectName(left ? "controllerStatusL" : "controllerStatusR");
      ctrl_status->setStyleSheet(QStringLiteral("color: #4b5563;"));
      controller_status_labels_[left ? 0 : 1] = ctrl_status;
      layout->addWidget(ctrl_status, static_cast<int>(kMotorCount + 4), 0, 1, 7);
      return group;
    };

  // Keep telemetry readable without forcing RViz's minimum height beyond
  // the screen. Fault and health summaries scroll together with their arm.
  auto * telemetry_scroll = new QScrollArea(this);
  telemetry_scroll->setObjectName(QStringLiteral("motorTelemetryScroll"));
  telemetry_scroll->setWidgetResizable(true);
  telemetry_scroll->setFrameShape(QFrame::NoFrame);
  telemetry_scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAsNeeded);
  telemetry_scroll->horizontalScrollBar()->setSingleStep(12);
  auto * telemetry = new QWidget(telemetry_scroll);
  auto * telemetry_layout = new QVBoxLayout(telemetry);
  telemetry_layout->setContentsMargins(0, 0, 0, 0);
  telemetry_layout->addWidget(make_group(true));
  telemetry_layout->addWidget(make_group(false));
  telemetry_layout->addStretch();
  telemetry_scroll->setWidget(telemetry);
  root->addWidget(telemetry_scroll, 1);

  auto * rearm_row = new QHBoxLayout();
  auto * rearm = new QPushButton(this);
  rearm->setStyleSheet(QString::fromUtf8(kRearmButtonQss));
  rearm->setEnabled(false);
  rearm_buttons_[0] = rearm;
  connect(rearm, &QPushButton::clicked, this, [this]() { rearmControl(true); });
  rearm_row->addWidget(rearm);
  root->addLayout(rearm_row);

  auto * buttons = new QHBoxLayout();
  reset_peaks_button_ = new QPushButton(this);
  buttons->addWidget(reset_peaks_button_);
  buttons->addStretch();
  root->addLayout(buttons);

  connect(lang_button_, &QToolButton::toggled, this, [this](bool checked) {
    if (english_ != checked) {
      english_ = checked;
      applyLanguage();
      Q_EMIT configChanged();
    }
  });
  connect(settings_button_, &QToolButton::clicked, this, &MotorLoadPanel::openTopicsDialog);
  connect(dialog_buttons, &QDialogButtonBox::accepted, this, [this]() {
    if (joint_topic_edit_->text().trimmed().isEmpty() ||
      left_motor_topic_edit_->text().trimmed().isEmpty() ||
      right_motor_topic_edit_->text().trimmed().isEmpty() ||
      left_temperature_topic_edit_->text().trimmed().isEmpty() ||
      right_temperature_topic_edit_->text().trimmed().isEmpty())
    {
      status_label_->setText(trUi(
        "话题不能为空；请补全后再应用",
        "Topics cannot be empty; fill all fields before applying"));
      return;
    }
    applyTopics();
    topics_dialog_->accept();
  });
  connect(dialog_buttons, &QDialogButtonBox::rejected, topics_dialog_, &QDialog::reject);
  connect(joint_topic_edit_, &QLineEdit::returnPressed, this, &MotorLoadPanel::applyTopics);
  connect(left_motor_topic_edit_, &QLineEdit::returnPressed, this, &MotorLoadPanel::applyTopics);
  connect(right_motor_topic_edit_, &QLineEdit::returnPressed, this, &MotorLoadPanel::applyTopics);
  connect(left_temperature_topic_edit_, &QLineEdit::returnPressed, this, &MotorLoadPanel::applyTopics);
  connect(right_temperature_topic_edit_, &QLineEdit::returnPressed, this, &MotorLoadPanel::applyTopics);
  connect(reset_peaks_button_, &QPushButton::clicked, this, &MotorLoadPanel::resetPeaks);

  applyLanguage();
}

void MotorLoadPanel::applyLanguage()
{
  if (title_label_) {
    title_label_->setText(trUi("<b>双臂电机负载</b>", "<b>Dual-Arm Motor Load</b>"));
  }
  if (lang_button_) {
    lang_button_->setToolTip(trUi(
      "当前：中文（点击切换为英文）",
      "Current: English (Click for Chinese)"));
  }
  if (settings_button_) {
    settings_button_->setToolTip(trUi("配置遥测话题", "Configure Telemetry Topics"));
  }
  if (topics_dialog_) {
    topics_dialog_->setWindowTitle(trUi("电机负载监控设置", "Motor Load Monitor Settings"));
  }
  if (topics_group_) {
    topics_group_->setTitle(trUi("数据话题", "Data Topics"));
  }
  const std::array<std::pair<const char *, const char *>, 5> topic_labels = {{
    {"JointState 回退", "JointState Fallback"},
    {"左臂电机遥测", "Left Motor Telemetry"},
    {"右臂电机遥测", "Right Motor Telemetry"},
    {"左臂温度遥测", "Left Temp Telemetry"},
    {"右臂温度遥测", "Right Temp Telemetry"},
  }};
  for (std::size_t i = 0; i < 5; ++i) {
    if (topics_form_labels_[i]) {
      topics_form_labels_[i]->setText(trUi(
        QString::fromUtf8(topic_labels[i].first),
        QString::fromUtf8(topic_labels[i].second)));
    }
  }
  if (topics_ok_button_) topics_ok_button_->setText(trUi("应用并关闭", "Apply & Close"));
  if (topics_cancel_button_) topics_cancel_button_->setText(trUi("取消", "Cancel"));
  if (legend_label_) {
    legend_label_->setText(trUi(
      "绿色 ≤ 额定负载　黄色 > 额定负载　红色 ≥ 85% 峰值　白线 = 额定连续负载",
      "Green ≤ Rated   Yellow > Rated   Red ≥ 85% Peak   White Line = Continuous Rated"));
  }
  const std::array<std::pair<const char *, const char *>, 7> header_texts = {{
    {"电机", "Motor"},
    {"实时负载条", "Live Load"},
    {"当前", "Now"},
    {"温度", "Temp"},
    {"本次峰值", "Peak"},
    {"电机状态", "Health"},
    {"操作", "Action"},
  }};
  for (std::size_t arm = 0; arm < 2; ++arm) {
    if (arm_groups_[arm]) {
      arm_groups_[arm]->setTitle(arm == 0 ? trUi("左臂", "Left Arm") : trUi("右臂", "Right Arm"));
    }
    for (std::size_t c = 0; c < 7; ++c) {
      if (table_headers_[arm][c]) {
        table_headers_[arm][c]->setText(trUi(
          QString::fromUtf8(header_texts[c].first),
          QString::fromUtf8(header_texts[c].second)));
      }
    }
    if (gripper_name_labels_[arm]) {
      gripper_name_labels_[arm]->setText(trUi("夹爪", "Gripper"));
    }
  }
  for (auto * bar : left_bars_) {
    if (bar) bar->setEnglish(english_);
  }
  for (auto * bar : right_bars_) {
    if (bar) bar->setEnglish(english_);
  }
  for (auto * btn : recover_buttons_) {
    if (btn) {
      btn->setToolTip(trUi(
        "清除该电机故障并重新使能，成功后仍需人工重新布防",
        "Clear fault and re-enable this motor; manual rearm still required"));
    }
  }
  if (reset_peaks_button_) {
    reset_peaks_button_->setText(trUi("清除本次峰值", "Clear Peaks"));
  }
  for (std::size_t arm = 0; arm < 2; ++arm) {
    auto * fault_lbl = arm == 0 ? left_fault_label_ : right_fault_label_;
    if (last_safety_[arm] == std::chrono::steady_clock::time_point{}) {
      setTextIfChanged(fault_lbl, trUi("故障: 未收到", "Fault: Not received"));
    } else if (!last_safety_raw_[arm].isEmpty()) {
      auto msg = std::make_shared<std_msgs::msg::String>();
      msg->data = last_safety_raw_[arm].toStdString();
      const auto saved_time = last_safety_[arm];
      safetyAlertCallback(arm == 0, msg);
      last_safety_[arm] = saved_time;
    }
  }
  updateSourceStatus();
  updateMotorHealth();
  updateGuardStatus();
  updateBars();
  if (!node_) {
    setTextIfChanged(status_label_, trUi("等待 RViz 初始化", "Waiting for RViz init"));
    for (std::size_t arm = 0; arm < 2; ++arm) {
      setTextIfChanged(
        guard_labels_[arm],
        trUi("%1扭矩保护：状态未知，等待驱动", "%1 Torque Guard: Unknown, waiting for driver")
          .arg(arm == 0 ? trUi("左臂", "Left") : trUi("右臂", "Right")));
      setTextIfChanged(
        health_summary_labels_[arm],
        trUi("电机状态未知：等待反馈", "Motor health unknown: waiting for feedback"));
    }
  } else {
    refreshStatus();
  }
}

void MotorLoadPanel::openTopicsDialog()
{
  if (topics_dialog_) {
    topics_dialog_->exec();
  }
}

void MotorLoadPanel::onInitialize()
{
  node_ = std::make_shared<rclcpp::Node>("openarmx_motor_load_panel");
  subscribe();

  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);

  health_coalesce_timer_ = new QTimer(this);
  health_coalesce_timer_->setSingleShot(true);
  health_coalesce_timer_->setInterval(25);
  connect(health_coalesce_timer_, &QTimer::timeout, this, [this]() {
    if (health_dirty_) {
      health_dirty_ = false;
      updateMotorHealth();
    }
  });

  spin_timer_ = new QTimer(this);
  connect(spin_timer_, &QTimer::timeout, this, [this]() {
      if (executor_ && rclcpp::ok()) {
        executor_->spin_some();
      }
    });
  spin_timer_->start(25);  // 40 Hz persistent SingleThreadedExecutor

  ui_timer_ = new QTimer(this);
  connect(ui_timer_, &QTimer::timeout, this, &MotorLoadPanel::refreshStatus);
  ui_timer_->start(100);  // 10 Hz coalesced UI refresh
}

void MotorLoadPanel::scheduleCoalescedHealthUpdate()
{
  health_dirty_ = true;
  if (health_coalesce_timer_ && !health_coalesce_timer_->isActive()) {
    health_coalesce_timer_->start();
  }
}

void MotorLoadPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  QString value;
  if (config.mapGetString("joint_state_topic", &value) && !value.isEmpty()) {
    joint_topic_edit_->setText(value);
    joint_topic_ = value.toStdString();
  }
  if (config.mapGetString("left_motor_topic", &value) && !value.isEmpty()) {
    left_motor_topic_edit_->setText(value);
    left_motor_topic_ = value.toStdString();
  }
  if (config.mapGetString("right_motor_topic", &value) && !value.isEmpty()) {
    right_motor_topic_edit_->setText(value);
    right_motor_topic_ = value.toStdString();
  }
  if (config.mapGetString("left_temperature_topic", &value) && !value.isEmpty()) {
    left_temperature_topic_edit_->setText(value);
    left_temperature_topic_ = value.toStdString();
  }
  if (config.mapGetString("right_temperature_topic", &value) && !value.isEmpty()) {
    right_temperature_topic_edit_->setText(value);
    right_temperature_topic_ = value.toStdString();
  }
  if (config.mapGetString("language", &value)) {
    english_ = (value == "en");
    if (lang_button_) {
      QSignalBlocker blocker(lang_button_);
      lang_button_->setChecked(english_);
    }
    applyLanguage();
  }
  if (node_) {
    subscribe();
  }
}

void MotorLoadPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue("joint_state_topic", QString::fromStdString(joint_topic_));
  config.mapSetValue("left_motor_topic", QString::fromStdString(left_motor_topic_));
  config.mapSetValue("right_motor_topic", QString::fromStdString(right_motor_topic_));
  config.mapSetValue("left_temperature_topic", QString::fromStdString(left_temperature_topic_));
  config.mapSetValue("right_temperature_topic", QString::fromStdString(right_temperature_topic_));
  config.mapSetValue("language", english_ ? "en" : "zh");
}

void MotorLoadPanel::applyTopics()
{
  joint_topic_ = joint_topic_edit_->text().trimmed().toStdString();
  left_motor_topic_ = left_motor_topic_edit_->text().trimmed().toStdString();
  right_motor_topic_ = right_motor_topic_edit_->text().trimmed().toStdString();
  left_temperature_topic_ = left_temperature_topic_edit_->text().trimmed().toStdString();
  right_temperature_topic_ = right_temperature_topic_edit_->text().trimmed().toStdString();
  if (joint_topic_.empty() || left_motor_topic_.empty() || right_motor_topic_.empty() ||
    left_temperature_topic_.empty() || right_temperature_topic_.empty()) {
    status_label_->setText(trUi("话题不能为空", "Topics cannot be empty"));
    return;
  }
  subscribe();
}

void MotorLoadPanel::subscribe()
{
  if (!node_) {
    return;
  }
  joint_subscription_.reset();
  left_motor_subscription_.reset();
  right_motor_subscription_.reset();
  left_temperature_subscription_.reset();
  right_temperature_subscription_.reset();
  left_safety_subscription_.reset();
  right_safety_subscription_.reset();
  joint_subscription_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    joint_topic_, rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::JointState::SharedPtr message) {
      jointStateCallback(std::move(message));
    });
  left_motor_subscription_ = node_->create_subscription<std_msgs::msg::Float64MultiArray>(
    left_motor_topic_, rclcpp::SensorDataQoS(),
    [this](std_msgs::msg::Float64MultiArray::SharedPtr message) {
      motorTorqueCallback(true, std::move(message));
    });
  right_motor_subscription_ = node_->create_subscription<std_msgs::msg::Float64MultiArray>(
    right_motor_topic_, rclcpp::SensorDataQoS(),
    [this](std_msgs::msg::Float64MultiArray::SharedPtr message) {
      motorTorqueCallback(false, std::move(message));
    });
  left_temperature_subscription_ = node_->create_subscription<std_msgs::msg::Float64MultiArray>(
    left_temperature_topic_, rclcpp::SensorDataQoS(),
    [this](std_msgs::msg::Float64MultiArray::SharedPtr message) {
      motorTemperatureCallback(true, std::move(message));
    });
  right_temperature_subscription_ = node_->create_subscription<std_msgs::msg::Float64MultiArray>(
    right_temperature_topic_, rclcpp::SensorDataQoS(),
    [this](std_msgs::msg::Float64MultiArray::SharedPtr message) {
      motorTemperatureCallback(false, std::move(message));
    });
  const std::string node_ns = node_->get_namespace();
  const std::array<std::string, 2> prefixes = {
    hardwarePrefixForTopic(left_motor_topic_, node_ns, "openarmx_left_hardware_params"),
    hardwarePrefixForTopic(right_motor_topic_, node_ns, "openarmx_right_hardware_params")
  };
  const std::array<std::string, 2> gripper_prefixes = {
    gripperPrefixForArmPrefix(prefixes[0], true),
    gripperPrefixForArmPrefix(prefixes[1], false)
  };
  left_safety_topic_ = prefixes[0] + "safety_alert";
  right_safety_topic_ = prefixes[1] + "safety_alert";
  recover_clients_[0] = node_->create_client<openarmx_interfaces::srv::RecoverMotor>(
    prefixes[0] + "recover_motor");
  recover_clients_[1] = node_->create_client<openarmx_interfaces::srv::RecoverMotor>(
    prefixes[1] + "recover_motor");
  gripper_recover_clients_[0] = node_->create_client<openarmx_interfaces::srv::RecoverMotor>(
    gripper_prefixes[0] + "recover_motor");
  gripper_recover_clients_[1] = node_->create_client<openarmx_interfaces::srv::RecoverMotor>(
    gripper_prefixes[1] + "recover_motor");
  list_controllers_client_ = node_->create_client<controller_manager_msgs::srv::ListControllers>(
    "controller_manager/list_controllers");
  left_safety_subscription_ = node_->create_subscription<std_msgs::msg::String>(
    left_safety_topic_, rclcpp::QoS(1).reliable().transient_local(),
    [this](std_msgs::msg::String::SharedPtr message) {
      safetyAlertCallback(true, std::move(message));
    });
  right_safety_subscription_ = node_->create_subscription<std_msgs::msg::String>(
    right_safety_topic_, rclcpp::QoS(1).reliable().transient_local(),
    [this](std_msgs::msg::String::SharedPtr message) {
      safetyAlertCallback(false, std::move(message));
    });
  for (size_t arm=0; arm<2; ++arm) {
    const auto & prefix = prefixes[arm];
    const auto & gprefix = gripper_prefixes[arm];
    guard_subscriptions_[arm]=node_->create_subscription<openarmx_interfaces::msg::TorqueGuardStatus>(
      prefix + "torque_guard_status",rclcpp::QoS(1).reliable().transient_local(),
      [this,arm](openarmx_interfaces::msg::TorqueGuardStatus::ConstSharedPtr m){
        guard_invalid_[arm] = m->state>7 || !std::isfinite(m->trip_ratio) ||
          !std::isfinite(m->release_ratio) || m->release_ratio>=m->trip_ratio;
        if(guard_invalid_[arm])return; // retain the last valid event, invalidate its current-state claim
        guard_status_[arm]=*m;last_guard_[arm]=std::chrono::steady_clock::now();});
    health_subscriptions_[arm]=node_->create_subscription<std_msgs::msg::Float64MultiArray>(
      prefix + "motor_health",rclcpp::SensorDataQoS(),
      [this,arm](std_msgs::msg::Float64MultiArray::SharedPtr m){motorHealthCallback(arm==0,std::move(m));});
    trace_subscriptions_[arm]=node_->create_subscription<std_msgs::msg::Float64MultiArray>(
      prefix + "motor_state_trace",rclcpp::SensorDataQoS(),
      [this,arm](std_msgs::msg::Float64MultiArray::SharedPtr m){motorTraceCallback(arm==0,std::move(m));});
    gripper_telemetry_subscriptions_[arm]=node_->create_subscription<std_msgs::msg::Float64MultiArray>(
      gprefix + "gripper_telemetry", rclcpp::SensorDataQoS(),
      [this,arm](std_msgs::msg::Float64MultiArray::SharedPtr m){gripperTelemetryCallback(arm==0,std::move(m));});
    gripper_health_subscriptions_[arm]=node_->create_subscription<std_msgs::msg::Float64MultiArray>(
      gprefix + "motor_health", rclcpp::SensorDataQoS(),
      [this,arm](std_msgs::msg::Float64MultiArray::SharedPtr m){gripperHealthCallback(arm==0,std::move(m));});
  }
  health_received_.fill(false);
  gripper_telemetry_received_.fill(false);
  gripper_expected_active_.fill(false);
  gripper_control_mode_.fill(0);
  last_gripper_telemetry_.fill({});
  arm_joints_seen_in_js_.fill(false);
  gripper_joint_seen_in_js_.fill(false);
  motor_observed_.fill(false);
  last_health_.fill({});
  last_new_health_.fill({});
  last_safety_.fill({});
  last_safety_raw_.fill({});
  last_pause_text_.fill({});
  pause_first_cause_.fill({});
  pause_group_id_.fill({});
  pause_fault_epoch_.fill(0);
  pause_hw_rearming_.fill(false);
  pause_group_ready_.fill(false);
  pause_restore_target_.fill({});
  pause_fault_joint_.fill(-1);
  pause_has_inhibited_field_.fill(false);
  pause_inhibited_[0].fill(false);
  pause_inhibited_[1].fill(false);
  pause_transport_failed_.fill(false);
  recovered_in_pause_.fill(false);
  rearm_pending_.fill(false);
  list_controllers_in_flight_ = false;
  last_controller_poll_ = {};
  last_controller_response_ = {};
  active_arm_controllers_[0].clear();
  active_arm_controllers_[1].clear();
  updateControllerStatusLabels();
  for (auto *label : pause_labels_) label->setVisible(false);
  last_joint_state_ = {};
  last_telemetry_.fill({});
  telemetry_valid_.fill(false);
  temperature_telemetry_valid_.fill(false);
  status_label_->setText(
    trUi("等待 %1 和电机遥测", "Waiting for %1 and motor telemetry")
      .arg(QString::fromStdString(joint_topic_)));
}

void MotorLoadPanel::safetyAlertCallback(
  bool left, const std_msgs::msg::String::SharedPtr message)
{
  auto * label = left ? left_fault_label_ : right_fault_label_;
  if (!label || !message) {
    return;
  }
  last_safety_[left ? 0 : 1]=std::chrono::steady_clock::now();
  const QString raw = QString::fromStdString(message->data);
  const size_t arm=left ? 0 : 1;
  last_safety_raw_[arm] = raw;
  static const QRegularExpression kFirstRe(
    QStringLiteral("first=(left_|right_):J(\\d+):0x([0-9A-Fa-f]+)"));
  static const QRegularExpression kInhibitedRe(QStringLiteral("inhibited=([^\\s]+)"));
  static const QRegularExpression kGroupRe(QStringLiteral("group=([^\\s]+)"));
  static const QRegularExpression kFaultEpochRe(QStringLiteral("fault_epoch=(\\d+)"));
  static const QRegularExpression kRearmStateRe(QStringLiteral("rearm=([A-Z_]+)"));
  static const QRegularExpression kGroupReadyRe(QStringLiteral("group_ready=([01])"));
  static const QRegularExpression kRestoreTargetRe(QStringLiteral("restore_target=([^\\s]+)"));
  static const QRegularExpression kJointRe(QStringLiteral("J(\\d+)"));
  static const QRegularExpression kTxRe(
    QStringLiteral("tx_arm=(left_|right_) tx_joint=J(\\d+) errno=(\\d+) phase=([A-Z_]+)"));
  static const QRegularExpression kNonZeroFaultRe(
    QStringLiteral("J[0-9]+:0x0*[1-9A-Fa-f][0-9A-Fa-f]*"));
  static const QRegularExpression expression(QStringLiteral("J(\\d+):0x([0-9A-Fa-f]+)"));

  const auto group_match = kGroupRe.match(raw);
  if (group_match.hasMatch()) {
    pause_group_id_[arm] = group_match.captured(1);
  }
  const auto fe_match = kFaultEpochRe.match(raw);
  if (fe_match.hasMatch()) {
    pause_fault_epoch_[arm] = fe_match.captured(1).toULongLong();
  }
  const auto rearm_match = kRearmStateRe.match(raw);
  pause_hw_rearming_[arm] = rearm_match.hasMatch() &&
    (rearm_match.captured(1) == QStringLiteral("IN_PROGRESS"));
  const auto gready_match = kGroupReadyRe.match(raw);
  pause_group_ready_[arm] = gready_match.hasMatch() &&
    (gready_match.captured(1) == QStringLiteral("1"));
  const auto rtarget_match = kRestoreTargetRe.match(raw);
  pause_restore_target_[arm] = rtarget_match.hasMatch() ? rtarget_match.captured(1) : QString();

  if (raw.startsWith(QStringLiteral("MOTION_PAUSED"))) {
    QString cause=raw;
    QString first_key;
    const auto first=kFirstRe.match(raw);
    if (first.hasMatch()) {
      first_key = first.captured(0);
      const auto mask=first.captured(3).toUInt(nullptr,16);
      const int first_arm = first.captured(1) == "left_" ? 0 : 1;
      const int first_joint = first.captured(2).toInt() - 1;
      if (last_pause_text_[arm].isEmpty() || pause_first_cause_[arm] != first_key) {
        for (std::size_t j = 0; j < kMotorCount; ++j) {
          recovered_in_pause_[arm * kMotorCount + j] = false;
        }
      }
      pause_first_cause_[arm] = first_key;
      pause_fault_joint_[first_arm] = first_joint;
      const QString detail = mask ? decodeFaultMask(mask, english_) :
        (raw.contains("cause=CAN_TX_FAILED") ? trUi("CAN发送失败", "CAN TX failed") :
        raw.contains("UNEXPECTED_DISABLED") ? trUi("意外失能/非运行状态", "Unexpectedly disabled / not running")
                                            : trUi("反馈超时/无效", "Feedback timeout / invalid"));
      cause = trUi("首因：%1 J%2 0x%3（%4）", "First cause: %1 J%2 0x%3 (%4)")
        .arg(first_arm == 0 ? trUi("左臂", "Left") : trUi("右臂", "Right"))
        .arg(first_joint + 1).arg(mask,8,16,QLatin1Char('0')).arg(detail);
    }
    const auto inhibited_match = kInhibitedRe.match(raw);
    if (inhibited_match.hasMatch()) {
      pause_has_inhibited_field_[arm] = true;
      pause_inhibited_[arm].fill(false);
      const QString token = inhibited_match.captured(1);
      if (token != QStringLiteral("none")) {
        auto it = kJointRe.globalMatch(token);
        while (it.hasNext()) {
          const int joint_idx = it.next().captured(1).toInt() - 1;
          if (joint_idx >= 0 && joint_idx < static_cast<int>(kMotorCount)) {
            pause_inhibited_[arm][static_cast<std::size_t>(joint_idx)] = true;
          }
        }
      }
    } else {
      pause_has_inhibited_field_[arm] = false;
    }
    const bool transport=raw.contains("transport=CAN_TX_FAILED") || raw.contains("cause=CAN_TX_FAILED");
    pause_transport_failed_[arm] = transport;
    QString holding = trUi(
      "健康电机尝试受控保持，故障电机禁止控制",
      "Healthy motors attempting controlled hold; faulted motor inhibited");
    if (transport) {
      const auto tx=kTxRe.match(raw);
      holding = trUi(
        "CAN发送失败；保持/制动送达未确认",
        "CAN TX failed; hold/brake delivery unconfirmed");
      if (tx.hasMatch()) {
        holding += trUi("（%1 J%2，errno=%3，阶段=%4）", " (%1 J%2, errno=%3, phase=%4)")
          .arg(tx.captured(1)=="left_" ? trUi("左臂", "Left") : trUi("右臂", "Right"))
          .arg(tx.captured(2)).arg(tx.captured(3)).arg(tx.captured(4));
      }
    }
    QString action_hint;
    if (transport) {
      action_hint = trUi("需检查 CAN 通道并重启控制栈", "check CAN interface and restart control stack");
    } else if (pause_hw_rearming_[arm]) {
      action_hint = trUi("正在执行人工重新布防与接口核验…", "manual rearm & interface verification in progress…");
    } else if (pause_group_ready_[arm]) {
      action_hint = trUi("全部已配置电机反馈就绪，可点击下方按钮人工重新布防（不自动续跑）",
                         "all configured motors healthy; click Rearm below to resume (no auto-resume)");
    } else {
      action_hint = trUi("先用各行“重启”清单电机故障，待全部运行后点击下方按钮人工重新布防",
                         "reset faulted motor(s) per row first, then click Rearm below (no auto-resume)");
    }
    const QString target_info = (!pause_restore_target_[arm].isEmpty() &&
                                 pause_restore_target_[arm] != QStringLiteral("none"))
      ? trUi("；待恢复=%1", "; target=%1").arg(pause_restore_target_[arm])
      : QString();
    last_pause_text_[arm] = trUi(
      "%1：故障锁存暂停（#%2）；%3。%4；%5%6。",
      "%1: Fault latched pause (#%2); %3. %4; %5%6.")
      .arg(left ? trUi("左臂", "Left") : trUi("右臂", "Right"))
      .arg(static_cast<qulonglong>(pause_fault_epoch_[arm]))
      .arg(cause, holding, action_hint, target_info);
    setTextIfChanged(pause_labels_[arm], last_pause_text_[arm]);
    setStyleSheetIfChanged(
      pause_labels_[arm],
      pause_hw_rearming_[arm]
        ? QStringLiteral("color:#1d4ed8;background:#dbeafe;font-weight:bold;padding:6px;")
        : QStringLiteral("color:#991b1b;background:#fee2e2;font-weight:bold;padding:6px;"));
    pause_labels_[arm]->setVisible(true);
    updateMotorHealth();
  } else if (raw.startsWith(QStringLiteral("OK")) || raw.startsWith(QStringLiteral("MOTION_REARMED"))) {
    // Only a fresh healthy runtime can report OK after a latched pause.
    last_pause_text_[arm].clear();
    pause_first_cause_[arm].clear();
    pause_fault_joint_[arm] = -1;
    pause_has_inhibited_field_[arm] = false;
    pause_inhibited_[arm].fill(false);
    pause_transport_failed_[arm] = false;
    pause_hw_rearming_[arm] = false;
    pause_restore_target_[arm].clear();
    for (std::size_t j = 0; j < kMotorCount; ++j) {
      recovered_in_pause_[arm * kMotorCount + j] = false;
    }
    pause_labels_[arm]->setVisible(false);
    rearm_pending_[arm] = false;
    if (!rearm_pending_[0] && !rearm_pending_[1]) {
      queryControllerOccupancy();
    }
    updateMotorHealth();
  }
  if (raw.startsWith(QStringLiteral("OK")) && !kNonZeroFaultRe.match(raw).hasMatch()) {
    setTextIfChanged(
      label,
      trUi("故障码: 未报告（0x00000000）；使能状态见下方",
           "Fault code: None (0x00000000); see enable status below"));
    setStyleSheetIfChanged(label, QStringLiteral("color: #166534;"));
    return;
  }
  auto iterator = expression.globalMatch(raw);
  QStringList active_faults;
  while (iterator.hasNext()) {
    const auto match = iterator.next();
    bool ok = false;
    const uint32_t mask = match.captured(2).toUInt(&ok, 16);
    if (ok && mask != 0) {
      active_faults << trUi("J%1 0x%2（%3）", "J%1 0x%2 (%3)")
        .arg(match.captured(1)).arg(mask, 8, 16, QLatin1Char('0'))
        .arg(decodeFaultMask(mask, english_));
    }
  }
  const QString sep = english_ ? QStringLiteral("; ") : QStringLiteral("；");
  if (raw.startsWith(QStringLiteral("FAULT_LATCHED"))) {
    // Older drivers disable motors on this prefix. Show the cause above
    // the scroll area without claiming that the new hold path is active.
    last_pause_text_[arm] = trUi(
      "%1：硬件故障锁存；%2。健康电机保持状态未确认。",
      "%1: Hardware fault latched; %2. Healthy motor hold status unconfirmed.")
      .arg(left ? trUi("左臂", "Left") : trUi("右臂", "Right"))
      .arg(active_faults.isEmpty() ? raw : active_faults.join(sep));
    setTextIfChanged(pause_labels_[arm], last_pause_text_[arm]);
    setStyleSheetIfChanged(
      pause_labels_[arm],
      QStringLiteral("color:#991b1b;background:#fee2e2;font-weight:bold;padding:6px;"));
    pause_labels_[arm]->setVisible(true);
  }
  if (raw.startsWith(QStringLiteral("MOTION_PAUSED"))) {
    setTextIfChanged(label, last_pause_text_[arm] + (active_faults.isEmpty() ? QString() :
      trUi(" 当前故障：", " Active faults: ") + active_faults.join(sep)));
  } else if (active_faults.isEmpty() && raw.startsWith(QStringLiteral("FAULT_LATCHED"))) {
    setTextIfChanged(label, trUi("故障锁存: %1", "Fault latched: %1").arg(raw));
  } else if (active_faults.isEmpty() && raw.startsWith(QStringLiteral("MOTOR_HEALTH_FAULT"))) {
    setTextIfChanged(label, trUi("执行故障: %1", "Execution fault: %1").arg(raw));
  } else if (active_faults.isEmpty()) {
    setTextIfChanged(label, trUi("故障: 无电机故障码；%1", "Fault: No motor fault code; %1").arg(raw));
    setStyleSheetIfChanged(label, QStringLiteral("color: #92400e;"));
    return;
  } else {
    setTextIfChanged(label, trUi("故障: %1", "Fault: %1").arg(active_faults.join(sep)));
  }
  setStyleSheetIfChanged(label, QStringLiteral("color: #b91c1c; font-weight: bold;"));
}

void MotorLoadPanel::setTorque(bool left, std::size_t joint, double torque, bool valid)
{
  if (joint >= kMotorCount) {
    return;
  }
  const std::size_t index = (left ? kLeftOffset : kRightOffset) + joint;
  torque_[index] = torque;
  torque_valid_[index] = valid && std::isfinite(torque);
}

void MotorLoadPanel::jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr message)
{
  if (!message) {
    return;
  }
  std::array<bool, 2> saw_arm{{false, false}};
  std::array<bool, 2> saw_gripper{{false, false}};
  const bool has_effort = (message->name.size() == message->effort.size());
  for (std::size_t i = 0; i < message->name.size(); ++i) {
    const auto & name = message->name[i];
    bool left = false;
    bool right = false;
    std::size_t joint = kMotorCount;
    if (hasPrefix(name, "openarmx_left_joint")) {
      left = true;
      saw_arm[0] = true;
      const std::string prefix = "openarmx_left_joint";
      try { joint = static_cast<std::size_t>(std::stoul(name.substr(prefix.size())) - 1U); } catch (...) { joint = kMotorCount; }
    } else if (hasPrefix(name, "openarmx_right_joint")) {
      right = true;
      saw_arm[1] = true;
      const std::string prefix = "openarmx_right_joint";
      try { joint = static_cast<std::size_t>(std::stoul(name.substr(prefix.size())) - 1U); } catch (...) { joint = kMotorCount; }
    } else if (name == "openarmx_left_finger_joint1") {
      left = true; joint = 7; saw_gripper[0] = true;
    } else if (name == "openarmx_right_finger_joint1") {
      right = true; joint = 7; saw_gripper[1] = true;
    }
    // Older hardware builds reported gripper effort as a hard-coded zero.
    // Do not turn that placeholder into a believable load reading; J8 is
    // displayed only after the dedicated motor telemetry is available.
    if (has_effort && (left || right) && joint < 7 && !telemetry_valid_[left ? 0 : 1]) {
      setTorque(left, joint, message->effort[i], std::isfinite(message->effort[i]));
    }
  }
  arm_joints_seen_in_js_ = saw_arm;
  gripper_joint_seen_in_js_ = saw_gripper;
  last_joint_state_ = std::chrono::steady_clock::now();
  bars_dirty_ = true;
}

void MotorLoadPanel::motorTorqueCallback(
  bool left, const std_msgs::msg::Float64MultiArray::SharedPtr message)
{
  if (!message || message->data.size() < 12 || message->data[0] != 1.0) {
    return;
  }
  const std::size_t arm = left ? 0 : 1;
  const auto now = std::chrono::steady_clock::now();
  const bool dedicated_j8_fresh = gripper_telemetry_received_[arm] &&
    std::chrono::duration<double>(now - last_gripper_telemetry_[arm]).count() < 0.5;
  for (std::size_t i = 0; i < kMotorCount; ++i) {
    if (i == 7 && dedicated_j8_fresh) {
      continue;
    }
    const double torque = message->data[4 + i];
    setTorque(left, i, torque, std::isfinite(torque));
  }
  telemetry_valid_[arm] = true;
  last_telemetry_[arm] = now;
  bars_dirty_ = true;
}

void MotorLoadPanel::motorTemperatureCallback(
  bool left, const std_msgs::msg::Float64MultiArray::SharedPtr message)
{
  if (!message || message->data.size() < 12 || message->data[0] != 1.0) {
    return;
  }
  const std::size_t arm = left ? 0 : 1;
  const std::size_t offset = left ? kLeftOffset : kRightOffset;
  const auto now = std::chrono::steady_clock::now();
  const bool dedicated_j8_fresh = gripper_telemetry_received_[arm] &&
    std::chrono::duration<double>(now - last_gripper_telemetry_[arm]).count() < 0.5;
  for (std::size_t i = 0; i < kMotorCount; ++i) {
    if (i == 7 && dedicated_j8_fresh) {
      continue;
    }
    const double value = message->data[4 + i];
    temperature_[offset + i] = value;
    temperature_valid_[offset + i] = std::isfinite(value);
  }
  temperature_telemetry_valid_[arm] = true;
  last_temperature_telemetry_[arm] = now;
  bars_dirty_ = true;
}

void MotorLoadPanel::motorHealthCallback(
  bool left, const std_msgs::msg::Float64MultiArray::SharedPtr message)
{
  if (!message || message->data.size()!=61 || message->data[0]!=1) return;
  for (double v:message->data) if (!std::isfinite(v)) return;
  for (size_t i=0;i<8;++i) {
    const size_t b=5+i*7;
    if (message->data[b]!=i+1 || message->data[b+2]<-1 || message->data[b+2]>3 ||
        message->data[b+3]<0 || message->data[b+3]>4294967295.0) return;
  }
  const size_t arm=left ? 0 : 1;
  const auto now = std::chrono::steady_clock::now();
  const bool dedicated_j8_fresh = gripper_telemetry_received_[arm] &&
    std::chrono::duration<double>(now - last_gripper_telemetry_[arm]).count() < 0.5;
  for (size_t i=0;i<8;++i) {
    if (i == 7 && dedicated_j8_fresh) {
      continue;
    }
    const size_t b=5+i*7,idx=arm*8+i;
    motor_present_[idx]=message->data[b+1]!=0;
    motor_patterns_[idx]=static_cast<int>(message->data[b+2]);
    motor_faults_[idx]=static_cast<uint32_t>(message->data[b+3]);
    motor_feedback_age_ms_[idx]=message->data[b+4];
    motor_observed_[idx]=message->data[b+5]>0;
  }
  health_expected_active_[arm]=message->data[4]!=0;
  health_received_[arm]=true;
  last_health_[arm]=last_new_health_[arm]=now;
  scheduleCoalescedHealthUpdate();
}

void MotorLoadPanel::gripperTelemetryCallback(
  bool left, const std_msgs::msg::Float64MultiArray::SharedPtr message)
{
  // v1 schema: [1.0, motor_id, divider, torque, temp, sent, deferred, mode_code,
  //             pattern, error_code, rx_age_ms, sequence, health_enum, expected_active]
  if (!message || message->data.size() < 7 || message->data[0] != 1.0) {
    return;
  }
  const std::size_t arm = left ? 0 : 1;
  const std::size_t idx = arm * kMotorCount + 7;
  const double torque = message->data[3];
  const double temp = message->data[4];
  setTorque(left, 7, torque, std::isfinite(torque));
  temperature_[idx] = temp;
  temperature_valid_[idx] = std::isfinite(temp);

  if (message->data.size() >= 8 && std::isfinite(message->data[7])) {
    gripper_control_mode_[arm] = (message->data[7] >= 0.5) ? 1 : 0;
  }
  if (message->data.size() >= 14) {
    for (std::size_t k = 8; k < 14; ++k) {
      if (!std::isfinite(message->data[k])) {
        return;
      }
    }
    const int pattern = static_cast<int>(message->data[8]);
    if (pattern < -1 || pattern > 3 ||
        message->data[9] < 0.0 || message->data[9] > 4294967295.0)
    {
      return;
    }
    motor_present_[idx] = true;
    motor_patterns_[idx] = pattern;
    motor_faults_[idx] = static_cast<uint32_t>(message->data[9]);
    motor_feedback_age_ms_[idx] = message->data[10];
    motor_observed_[idx] = message->data[11] > 0.0;
    gripper_expected_active_[arm] = (message->data[13] != 0.0);
  }
  gripper_telemetry_received_[arm] = true;
  last_gripper_telemetry_[arm] = std::chrono::steady_clock::now();
  bars_dirty_ = true;
  scheduleCoalescedHealthUpdate();
}

void MotorLoadPanel::gripperHealthCallback(
  bool left, const std_msgs::msg::Float64MultiArray::SharedPtr message)
{
  // v2 single-motor schema: [2.0, seq, ros_sec, ros_nsec, expected_active,
  //                          motor_id, present, pattern, fault, age_ms, sequence, health]
  if (!message || message->data.size() != 12 || message->data[0] != 2.0) {
    return;
  }
  for (double v : message->data) {
    if (!std::isfinite(v)) {
      return;
    }
  }
  const int pattern = static_cast<int>(message->data[7]);
  if (pattern < -1 || pattern > 3 ||
      message->data[8] < 0.0 || message->data[8] > 4294967295.0)
  {
    return;
  }
  const std::size_t arm = left ? 0 : 1;
  const std::size_t idx = arm * kMotorCount + 7;
  motor_present_[idx] = message->data[6] != 0.0;
  motor_patterns_[idx] = pattern;
  motor_faults_[idx] = static_cast<uint32_t>(message->data[8]);
  motor_feedback_age_ms_[idx] = message->data[9];
  motor_observed_[idx] = message->data[10] > 0.0;
  gripper_expected_active_[arm] = message->data[4] != 0.0;
  gripper_telemetry_received_[arm] = true;
  last_gripper_telemetry_[arm] = std::chrono::steady_clock::now();
  scheduleCoalescedHealthUpdate();
}

rclcpp::Client<openarmx_interfaces::srv::RecoverMotor>::SharedPtr
MotorLoadPanel::recoverClientForMotor(std::size_t arm, std::size_t joint) const
{
  if (arm >= kArmCount) {
    return nullptr;
  }
  if (joint == 7 && gripper_recover_clients_[arm] && gripper_recover_clients_[arm]->service_is_ready()) {
    return gripper_recover_clients_[arm];
  }
  return recover_clients_[arm];
}

void MotorLoadPanel::motorTraceCallback(
  bool left, const std_msgs::msg::Float64MultiArray::SharedPtr message)
{
  // Compatibility with a control process started before motor_health existed.
  const size_t arm=left ? 0 : 1;
  const auto now=std::chrono::steady_clock::now();
  if (last_new_health_[arm]!=std::chrono::steady_clock::time_point{}) return;
  if (!message || message->data.size()!=123 || message->data[0]!=2) return;
  for (double v:message->data) if (!std::isfinite(v)) return;
  for (size_t i=0;i<7;++i) {
    const size_t b=4+i*17;
    if (message->data[b]!=i+1 || message->data[b+8]<0 || message->data[b+8]>4294967295.0) return;
  }
  const double now_seconds=std::chrono::duration<double>(now.time_since_epoch()).count();
  for (size_t i=0;i<8;++i) {
    const size_t idx=arm*8+i;
    motor_present_[idx]=true;motor_observed_[idx]=false;motor_patterns_[idx]=-1;
    motor_faults_[idx]=0;motor_feedback_age_ms_[idx]=-1;
    if (i==7) continue; // old trace does not contain J8; explicitly unknown
    const size_t b=4+i*17;
    const auto can_id=static_cast<uint32_t>(message->data[b+8]);
    motor_observed_[idx]=message->data[b+3]>0 && ((can_id>>24)&31)==2;
    motor_patterns_[idx]=static_cast<int>((can_id>>22)&3);
    motor_faults_[idx]=(can_id>>16)&63;
    const double age=(now_seconds-message->data[b+1]-message->data[b+2]*1e-9)*1000.0;
    if (age < -50) motor_observed_[idx]=false; // legacy clocks must share one host
    motor_feedback_age_ms_[idx]=std::max(0.0,age);
  }
  health_expected_active_[arm]=false; // unavailable in legacy schema, not guessed
  health_received_[arm]=true;last_health_[arm]=now;
  scheduleCoalescedHealthUpdate();
}

void MotorLoadPanel::updateValueLabelStyle(std::size_t idx)
{
  auto * val_label = idx < 8 ? left_value_labels_[idx] : right_value_labels_[idx - 8];
  if (!val_label) {
    return;
  }
  QString css;
  if (row_problem_[idx]) {
    css += QStringLiteral("background:#fee2e2;");
  }
  if (value_guard_highlight_[idx]) {
    css += QStringLiteral("color:#b91c1c;font-weight:bold;");
  }
  setStyleSheetIfChanged(val_label, css);
}

void MotorLoadPanel::updateMotorHealth()
{
  const auto now=std::chrono::steady_clock::now();
  for (size_t arm=0;arm<2;++arm) {
    const double elapsed=health_received_[arm] ?
      std::chrono::duration<double,std::milli>(now-last_health_[arm]).count() : 0;
    auto * fault_label=arm==0 ? left_fault_label_ : right_fault_label_;
    if (last_safety_[arm]!=std::chrono::steady_clock::time_point{} &&
        std::chrono::duration<double>(now-last_safety_[arm]).count()>.5) {
      setTextIfChanged(
        fault_label,
        trUi("故障码: 消息已断流，当前未知", "Fault code: Stream lost, currently unknown") +
          (last_pause_text_[arm].isEmpty() ? QString() : trUi("；最后报告：", "; last report: ") + last_pause_text_[arm]));
      setStyleSheetIfChanged(fault_label, QStringLiteral("color:#b91c1c;font-weight:bold;"));
      if (!last_pause_text_[arm].isEmpty()) {
        setTextIfChanged(
          pause_labels_[arm],
          trUi("状态断流，当前保持不可确认；最后报告：", "Stream lost, hold unconfirmed; last report: ") + last_pause_text_[arm]);
      }
    }
    QStringList issues;
    bool unknown=false,all_running=true;
    const bool legacy=last_new_health_[arm]==std::chrono::steady_clock::time_point{};
    const bool joint_fresh = last_joint_state_ != std::chrono::steady_clock::time_point{} &&
      std::chrono::duration<double>(now - last_joint_state_).count() < 0.5;
    for (size_t i=0;i<8;++i) {
      const size_t idx=arm*8+i;
      const bool use_gripper_stream = (i == 7 && gripper_telemetry_received_[arm]);
      const double slot_elapsed = use_gripper_stream ?
        std::chrono::duration<double,std::milli>(now - last_gripper_telemetry_[arm]).count() :
        elapsed;
      const bool slot_received = use_gripper_stream ? true : health_received_[arm];
      const bool slot_expected_active = use_gripper_stream ?
        gripper_expected_active_[arm] : health_expected_active_[arm];
      const bool slot_legacy = use_gripper_stream ? false : legacy;
      QString text,color="#92400e";
      const double age=motor_feedback_age_ms_[idx]+slot_elapsed;
      const bool bare_flange_j8 = (i == 7) && !use_gripper_stream && !gripper_joint_seen_in_js_[arm] && (
        (health_received_[arm] && elapsed <= 500 && !motor_present_[idx]) ||
        (!health_received_[arm] && joint_fresh && arm_joints_seen_in_js_[arm]));
      if (!bare_flange_j8 && motor_present_[idx] && motor_patterns_[idx]!=2) all_running=false;
      bool problem=false;
      if (bare_flange_j8) {text=trUi("未装配 / 裸法兰", "Unmounted / Flange");color="#6b7280";}
      else if (!slot_received) { text=trUi("未知", "Unknown");unknown=true; }
      else if (slot_elapsed>500) { text=trUi("状态断流", "Stream Lost");problem=true; }
      else if (!motor_present_[idx]) {text=trUi("未配置", "Not Configured");color="#6b7280";}
      else if (!motor_observed_[idx]) {text=trUi("无反馈/未知", "No Feedback");unknown=true;}
      else if (age>500) {text=trUi("反馈超时", "Timeout");problem=true;}
      else if (motor_faults_[idx]) {text=trUi("故障：%1", "Fault: %1").arg(decodeFaultMask(motor_faults_[idx], english_));problem=true;}
      else if (motor_patterns_[idx]==2) {
        text = (i == 7 && use_gripper_stream && gripper_control_mode_[arm] == 1)
          ? trUi("运行 (CSP)", "Running (CSP)") : trUi("运行", "Running");
        color="#166534";
      }
      else if (motor_patterns_[idx]==0) {text=trUi("失能 Reset", "Reset (Off)");problem=slot_expected_active || slot_legacy;}
      else if (motor_patterns_[idx]==1) {text=trUi("标定", "Calibrating");problem=slot_expected_active;}
      else {text=trUi("未知模式", "Unknown Mode");unknown=true;}
      if (problem) {color="#b91c1c";issues << QStringLiteral("J%1 %2").arg(i+1).arg(text);}
      row_problem_[idx] = problem;
      const QString row_background = problem ? QStringLiteral("background:#fee2e2;") : QString();
      // Only style plain row cells (0=name, 1=bar, 3=temperature, 4=observed);
      // cell 2 (value) merges guard highlight, cell 5 (health) gets full label CSS,
      // and cell 6 (recover button) keeps its own button QSS without clobbering.
      for (std::size_t col : {std::size_t{0}, std::size_t{1}, std::size_t{3}, std::size_t{4}}) {
        setStyleSheetIfChanged(motor_row_widgets_[idx][col], row_background);
      }
      updateValueLabelStyle(idx);
      auto * label=motor_health_labels_[idx];
      setTextIfChanged(label, text);
      setStyleSheetIfChanged(
        label,
        QStringLiteral("color:%1;font-weight:bold;%2%3")
          .arg(color, row_background, problem ? QStringLiteral("padding:3px;") : QString()));
      QString tip = bare_flange_j8
        ? trUi("当前未装配 J8 夹爪（裸法兰 / ee_type=none）", "J8 gripper not mounted (bare flange / ee_type=none)")
        : trUi("反馈模式=%1；故障=0x%2；反馈年龄=%3 ms；硬件请求使能=%4",
               "Mode=%1; Fault=0x%2; Age=%3 ms; HW Requested Active=%4")
            .arg(motor_patterns_[idx]).arg(motor_faults_[idx],8,16,QLatin1Char('0'))
            .arg(motor_feedback_age_ms_[idx]<0 ? -1 : age,0,'f',1)
            .arg(slot_expected_active ? trUi("是", "Yes") : trUi("否或旧驱动未知", "No / Unknown (legacy)"));
      if (i == 7 && use_gripper_stream) {
        tip += trUi("；夹爪驱动模式=%1", "; Gripper Driver Mode=%1")
          .arg(gripper_control_mode_[arm] == 1 ? QStringLiteral("CSP") : QStringLiteral("MIT"));
      }
      if (label && label->toolTip() != tip) {
        label->setToolTip(tip);
      }
      auto *recover = recover_buttons_[idx];
      if (recover) {
        const bool transport_blocked = pause_transport_failed_[0] || pause_transport_failed_[1];
        const bool still_inhibited = pause_has_inhibited_field_[arm]
          ? pause_inhibited_[arm][i]
          : (pause_fault_joint_[arm] == static_cast<int>(i) &&
             !last_pause_text_[arm].isEmpty() && !recovered_in_pause_[idx]);
        const bool recoverable = !bare_flange_j8 && slot_received && slot_elapsed <= 500.0 &&
          motor_present_[idx] && !transport_blocked &&
          (motor_faults_[idx] != 0 || motor_patterns_[idx] == 0 ||
           motor_patterns_[idx] == 1 || age > 500.0 || still_inhibited);
        auto client = recoverClientForMotor(arm, i);
        recover->setEnabled(recoverable && !recover_pending_[idx] &&
          client && client->service_is_ready());
        const QString btn_text = recover_pending_[idx] ? trUi("处理中", "Busy") : trUi("重启", "Reset");
        if (recover->text() != btn_text) {
          recover->setText(btn_text);
        }
      }
    }
    auto * summary=health_summary_labels_[arm];
    const QString sep = english_ ? QStringLiteral("; ") : QStringLiteral("；");
    setTextIfChanged(
      summary,
      issues.isEmpty() ?
        (unknown
          ? trUi("电机状态：部分未知，不能确认全部使能", "Motor health: Partially unknown, cannot confirm all enabled")
          : (all_running
              ? trUi("电机状态：所有已配置电机均在运行", "Motor health: All configured motors running")
              : trUi("电机状态：非运行，控制栈未请求使能", "Motor health: Not running (control stack idle)"))) :
        trUi("电机异常：%1", "Motor fault: %1").arg(issues.join(sep)));
    setStyleSheetIfChanged(
      summary,
      issues.isEmpty() ? QStringLiteral("color:#92400e;") :
        QStringLiteral("color:#b91c1c;background:#fee2e2;padding:5px;font-weight:bold;"));
    if (arm == 0 && rearm_buttons_[0]) {
      const bool left_paused = !last_pause_text_[0].isEmpty();
      const bool right_paused = !last_pause_text_[1].isEmpty();
      const bool any_paused = left_paused || right_paused;
      const bool transport_blocked = pause_transport_failed_[0] || pause_transport_failed_[1];
      const bool hw_rearming = pause_hw_rearming_[0] || pause_hw_rearming_[1];
      const bool busy = rearm_pending_[0] || rearm_pending_[1] || hw_rearming;
      const bool left_ready_srv = recover_clients_[0] && recover_clients_[0]->service_is_ready();
      const bool right_ready_srv = recover_clients_[1] && recover_clients_[1]->service_is_ready();
      const bool service_ready =
        (left_paused && left_ready_srv) || (right_paused && right_ready_srv) ||
        (!any_paused && (left_ready_srv || right_ready_srv));
      rearm_buttons_[0]->setEnabled(!busy && any_paused && !transport_blocked && service_ready);
      if (transport_blocked && any_paused) {
        const QString txt = trUi("CAN发送失败，请重启控制栈", "CAN TX Failed — Restart Control Stack");
        if (rearm_buttons_[0]->text() != txt) {
          rearm_buttons_[0]->setText(txt);
        }
        rearm_buttons_[0]->setToolTip(trUi(
          "检测到 CAN 发送失败锁存，硬件禁止在线重新布防；请检查 CAN 通道并重启控制栈",
          "CAN TX failure latched; online rearm prohibited. Check CAN interface and restart stack."));
      } else {
        QString idle_label = trUi("恢复双臂控制", "Rearm Both Arms");
        if (left_paused && !right_paused) {
          idle_label = trUi("恢复左臂控制", "Rearm Left Arm");
        } else if (!left_paused && right_paused) {
          idle_label = trUi("恢复右臂控制", "Rearm Right Arm");
        }
        const QString next_rearm_text = busy ? trUi("恢复控制中…", "Rearming…") : idle_label;
        if (rearm_buttons_[0]->text() != next_rearm_text) {
          rearm_buttons_[0]->setText(next_rearm_text);
        }
        rearm_buttons_[0]->setToolTip(trUi(
          "同暂停组单次人工确认只发一次 REARM_CONTROL：核验双臂反馈后 STRICT 激活运动控制器并复核接口归属",
          "Sends a single REARM_CONTROL per pause group: verifies feedback, STRICT-activates controllers, and validates interfaces"));
      }
    }
  }
}

void MotorLoadPanel::recoverMotor(bool left, std::size_t joint)
{
  const std::size_t arm = left ? 0 : 1;
  const std::size_t index = arm * kMotorCount + joint;
  auto client = recoverClientForMotor(arm, joint);
  if (joint >= kMotorCount || !client || recover_pending_[index]) {
    return;
  }
  const auto answer = QMessageBox::warning(
    this, trUi("确认重启电机", "Confirm Motor Reset"),
    trUi(
      "将对 %1 J%2 发送清错并重新使能命令。\n\n"
      "请确认已排除线路、供电、机械卡阻、负载和温度原因，"
      "并已对可能下坠的机构完成支撑。\n\n"
      "恢复成功后全局运动锁存仍需人工重新布防。",
      "This will clear faults and re-enable %1 J%2.\n\n"
      "Confirm wiring, power, mechanical jam, load, and temperature issues are resolved, "
      "and support any mechanism that may drop.\n\n"
      "Manual rearm is still required after recovery.")
      .arg(left ? trUi("左臂", "Left Arm") : trUi("右臂", "Right Arm"))
      .arg(joint + 1),
    QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
  if (answer != QMessageBox::Yes) {
    return;
  }
  sendRecoverMotorRequest(left, joint);
}

void MotorLoadPanel::sendRecoverMotorRequest(bool left, std::size_t joint)
{
  const std::size_t arm = left ? 0 : 1;
  const std::size_t index = arm * kMotorCount + joint;
  if (joint >= kMotorCount || recover_pending_[index]) {
    return;
  }
  auto client = recoverClientForMotor(arm, joint);
  if (!client || !client->service_is_ready()) {
    status_label_->setText(trUi("恢复服务尚未就绪", "Recovery service not ready"));
    return;
  }
  recover_pending_[index] = true;
  const uint64_t generation = ++recover_generation_[index];
  recover_started_[index] = std::chrono::steady_clock::now();
  recover_buttons_[index]->setEnabled(false);
  recover_buttons_[index]->setText(trUi("处理中", "Busy"));
  transient_status_until_ = recover_started_[index] + std::chrono::seconds(5);
  setTextIfChanged(
    status_label_,
    trUi("正在恢复%1 J%2…", "Recovering %1 J%2…")
      .arg(left ? trUi("左臂", "Left") : trUi("右臂", "Right")).arg(joint + 1));
  setStyleSheetIfChanged(status_label_, QStringLiteral(
    "QLabel { color: #374151; background: #f3f4f6; padding: 6px; border-radius: 4px; }"));
  auto request = std::make_shared<openarmx_interfaces::srv::RecoverMotor::Request>();
  request->operation = openarmx_interfaces::srv::RecoverMotor::Request::CLEAR_AND_ENABLE;
  request->joint_index = static_cast<uint8_t>(joint + 1);
  request->operator_confirmed = true;
  QPointer<MotorLoadPanel> guard(this);
  client->async_send_request(request,
    [guard, arm, index, generation](rclcpp::Client<openarmx_interfaces::srv::RecoverMotor>::SharedFuture future) {
      if (!guard || !guard->recover_pending_[index] ||
          guard->recover_generation_[index] != generation)
      {
        return;
      }
      const auto response = future.get();
      guard->transient_status_until_ = std::chrono::steady_clock::now() + std::chrono::seconds(4);
      setTextIfChanged(
        guard->status_label_,
        guard->trUi("%1J%2：%3", "%1 J%2: %3")
          .arg(arm == 0 ? guard->trUi("左臂 ", "Left") : guard->trUi("右臂 ", "Right"))
          .arg(index % kMotorCount + 1)
          .arg(QString::fromStdString(response->message)));
      if (response->success) {
        guard->recovered_in_pause_[index] = true;
        setStyleSheetIfChanged(guard->status_label_, QStringLiteral(
          "QLabel { color: #166534; background: #dcfce7; padding: 6px; border-radius: 4px; }"));
      } else {
        if (response->pattern == 2 && response->fault == 0) {
          guard->recovered_in_pause_[index] = true;
        }
        setStyleSheetIfChanged(guard->status_label_, QStringLiteral(
          "QLabel { color: #991b1b; background: #fee2e2; padding: 6px; border-radius: 4px; }"));
      }
      const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - guard->recover_started_[index]).count();
      const int delay = std::max(0, 450 - static_cast<int>(elapsed));
      QTimer::singleShot(delay, guard, [guard, index, generation]() {
        if (!guard || guard->recover_generation_[index] != generation) {
          return;
        }
        guard->recover_pending_[index] = false;
        guard->updateMotorHealth();
      });
      guard->updateMotorHealth();
    });
}

void MotorLoadPanel::rearmControl(bool left)
{
  if (pause_transport_failed_[0] || pause_transport_failed_[1]) {
    transient_status_until_ = std::chrono::steady_clock::now() + std::chrono::seconds(4);
    setTextIfChanged(
      status_label_,
      trUi("CAN 发送失败锁存存在，请检查 CAN 通道后重启控制栈",
           "CAN TX failure latched; check CAN interface and restart control stack"));
    setStyleSheetIfChanged(status_label_, QStringLiteral(
      "QLabel { color: #991b1b; background: #fee2e2; padding: 6px; border-radius: 4px; }"));
    return;
  }
  if (rearm_pending_[0] || rearm_pending_[1] || pause_hw_rearming_[0] || pause_hw_rearming_[1]) {
    return;
  }

  const bool left_paused = !last_pause_text_[0].isEmpty();
  const bool right_paused = !last_pause_text_[1].isEmpty();
  const bool left_ready = recover_clients_[0] && recover_clients_[0]->service_is_ready();
  const bool right_ready = recover_clients_[1] && recover_clients_[1]->service_is_ready();

  // Deduplicate by pause group: within a shared pause group (same process/namespace),
  // send REARM_CONTROL ONLY ONCE to a single ready service so both arms never race
  // on SwitchController. Distinct groups (different non-empty group_id) are handled separately.
  std::vector<std::size_t> target_arms;
  if (left_paused && right_paused) {
    const bool distinct_groups =
      !pause_group_id_[0].isEmpty() && !pause_group_id_[1].isEmpty() &&
      pause_group_id_[0] != pause_group_id_[1];
    if (distinct_groups) {
      if (left_ready) target_arms.push_back(0);
      if (right_ready) target_arms.push_back(1);
    } else {
      const std::size_t primary = left ? 0 : 1;
      const std::size_t secondary = left ? 1 : 0;
      if (recover_clients_[primary] && recover_clients_[primary]->service_is_ready()) {
        target_arms.push_back(primary);
      } else if (recover_clients_[secondary] && recover_clients_[secondary]->service_is_ready()) {
        target_arms.push_back(secondary);
      }
    }
  } else if (left_paused) {
    if (left_ready) target_arms.push_back(0);
  } else if (right_paused) {
    if (right_ready) target_arms.push_back(1);
  } else {
    // Fallback if triggered programmatically without a cached pause label: single service only.
    const std::size_t primary = left ? 0 : 1;
    const std::size_t secondary = left ? 1 : 0;
    if (recover_clients_[primary] && recover_clients_[primary]->service_is_ready()) {
      target_arms.push_back(primary);
    } else if (recover_clients_[secondary] && recover_clients_[secondary]->service_is_ready()) {
      target_arms.push_back(secondary);
    }
  }

  if (target_arms.empty()) {
    transient_status_until_ = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    setTextIfChanged(
      status_label_,
      trUi("重新布防服务尚未就绪，请等待服务连接后再点击",
           "Rearm service not ready; wait for connection"));
    return;
  }

  const auto now = std::chrono::steady_clock::now();
  const uint64_t generation = ++rearm_generation_;
  rearm_batch_started_ = now;
  for (std::size_t a : target_arms) {
    rearm_pending_[a] = true;
    rearm_started_[a] = now;
  }
  rearm_buttons_[0]->setEnabled(false);
  rearm_buttons_[0]->setText(trUi("恢复控制中…", "Rearming…"));
  transient_status_until_ = now + std::chrono::seconds(5);
  const QString target_desc = target_arms.size() == 2
    ? trUi("两个独立暂停组", "two independent pause groups")
    : (target_arms.front() == 0 ? trUi("左臂服务（整组）", "left service (group)")
                                : trUi("右臂服务（整组）", "right service (group)"));
  setTextIfChanged(
    status_label_,
    trUi("正在通过%1重新布防并核验控制器…", "Rearming & verifying controllers via %1…").arg(target_desc));
  setStyleSheetIfChanged(status_label_, QStringLiteral(
    "QLabel { color: #1d4ed8; background: #dbeafe; padding: 6px; border-radius: 4px; }"));

  struct RearmBatch
  {
    int remaining{0};
    bool all_ok{true};
    bool any_verified{false};
    QStringList messages;
  };
  auto batch = std::make_shared<RearmBatch>();
  batch->remaining = static_cast<int>(target_arms.size());
  QPointer<MotorLoadPanel> guard(this);

  for (std::size_t arm : target_arms) {
    auto request = std::make_shared<openarmx_interfaces::srv::RecoverMotor::Request>();
    request->operation = openarmx_interfaces::srv::RecoverMotor::Request::REARM_CONTROL;
    request->joint_index = 0;
    request->operator_confirmed = true;
    recover_clients_[arm]->async_send_request(request,
      [guard, batch, arm, generation](
        rclcpp::Client<openarmx_interfaces::srv::RecoverMotor>::SharedFuture future)
      {
        if (!guard || guard->rearm_generation_ != generation) {
          return;
        }
        const auto response = future.get();
        batch->all_ok = batch->all_ok && response->success;
        batch->any_verified = batch->any_verified || response->verified;
        batch->messages << guard->trUi("%1：%2", "%1: %2")
          .arg(arm == 0 ? guard->trUi("左臂", "Left") : guard->trUi("右臂", "Right"),
               QString::fromStdString(response->message));
        if (--batch->remaining > 0) {
          return;
        }
        guard->transient_status_until_ = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        setTextIfChanged(guard->status_label_, batch->messages.join(QStringLiteral(" | ")));
        if (!batch->all_ok) {
          setStyleSheetIfChanged(guard->status_label_,
            QStringLiteral("QLabel { color: #991b1b; background: #fee2e2; padding: 6px; border-radius: 4px; }"));
        } else if (batch->any_verified) {
          setStyleSheetIfChanged(guard->status_label_,
            QStringLiteral("QLabel { color: #166534; background: #dcfce7; padding: 6px; border-radius: 4px; }"));
        } else {
          setStyleSheetIfChanged(guard->status_label_,
            QStringLiteral("QLabel { color: #92400e; background: #fef3c7; padding: 6px; border-radius: 4px; }"));
        }
        guard->queryControllerOccupancy();
        const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::steady_clock::now() - guard->rearm_batch_started_).count();
        const int delay = std::max(0, 600 - static_cast<int>(elapsed));
        QTimer::singleShot(delay, guard, [guard, generation]() {
          if (!guard || guard->rearm_generation_ != generation) {
            return;
          }
          guard->rearm_pending_[0] = false;
          guard->rearm_pending_[1] = false;
          guard->updateMotorHealth();
        });
      });
  }
}

void MotorLoadPanel::queryControllerOccupancy()
{
  if (!list_controllers_client_ || list_controllers_in_flight_ ||
      !list_controllers_client_->service_is_ready())
  {
    return;
  }
  list_controllers_in_flight_ = true;
  last_controller_poll_ = std::chrono::steady_clock::now();
  QPointer<MotorLoadPanel> guard(this);
  auto req = std::make_shared<controller_manager_msgs::srv::ListControllers::Request>();
  list_controllers_client_->async_send_request(
    req,
    [guard](rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedFuture future) {
      if (!guard) {
        return;
      }
      guard->list_controllers_in_flight_ = false;
      const auto resp = future.get();
      if (!resp) {
        return;
      }
      guard->active_arm_controllers_[0].clear();
      guard->active_arm_controllers_[1].clear();
      for (const auto & ctrl : resp->controller) {
        if (ctrl.state != "active") {
          continue;
        }
        bool owns_left = false;
        bool owns_right = false;
        for (const auto & iface : ctrl.claimed_interfaces) {
          if (iface.find("openarmx_left_joint") == 0) {
            owns_left = true;
          } else if (iface.find("openarmx_right_joint") == 0) {
            owns_right = true;
          }
        }
        if (owns_left) {
          guard->active_arm_controllers_[0] << QString::fromStdString(ctrl.name);
        }
        if (owns_right) {
          guard->active_arm_controllers_[1] << QString::fromStdString(ctrl.name);
        }
      }
      guard->last_controller_response_ = std::chrono::steady_clock::now();
      guard->updateControllerStatusLabels();
    });
}

void MotorLoadPanel::updateControllerStatusLabels()
{
  const auto now = std::chrono::steady_clock::now();
  const bool fresh = last_controller_response_ != std::chrono::steady_clock::time_point{} &&
    std::chrono::duration<double>(now - last_controller_response_).count() < 3.5;
  for (std::size_t arm = 0; arm < kArmCount; ++arm) {
    auto * label = controller_status_labels_[arm];
    if (!label) {
      continue;
    }
    if (!fresh) {
      setTextIfChanged(
        label,
        trUi("控制器占用：未连接 controller_manager", "Controller occupancy: controller_manager unavailable"));
      setStyleSheetIfChanged(label, QStringLiteral("color: #6b7280;"));
      continue;
    }
    const auto & active = active_arm_controllers_[arm];
    if (active.isEmpty()) {
      setTextIfChanged(
        label,
        trUi("控制器占用：无活动运动控制器（inactive）", "Controller occupancy: none active (inactive)"));
      setStyleSheetIfChanged(label, QStringLiteral("color: #92400e;font-weight:bold;"));
    } else if (active.size() == 1) {
      setTextIfChanged(
        label,
        trUi("控制器占用：%1（active）", "Controller occupancy: %1 (active)").arg(active.front()));
      setStyleSheetIfChanged(label, QStringLiteral("color: #166534;"));
    } else {
      setTextIfChanged(
        label,
        trUi("控制器冲突（多重占用）：%1", "Controller conflict (multiple active): %1")
          .arg(active.join(QStringLiteral(", "))));
      setStyleSheetIfChanged(
        label,
        QStringLiteral("color: #991b1b;background:#fee2e2;padding:3px;font-weight:bold;"));
    }
  }
}

void MotorLoadPanel::updateBars()
{
  const auto now = std::chrono::steady_clock::now();
  for (std::size_t arm = 0; arm < kArmCount; ++arm) {
    const bool telemetry_fresh = telemetry_valid_[arm] &&
      std::chrono::duration<double>(now - last_telemetry_[arm]).count() < 0.5;
    const bool temperature_fresh = temperature_telemetry_valid_[arm] &&
      std::chrono::duration<double>(now - last_temperature_telemetry_[arm]).count() < 0.5;
    const bool gripper_fresh = gripper_telemetry_received_[arm] &&
      std::chrono::duration<double>(now - last_gripper_telemetry_[arm]).count() < 0.5;
    auto & bars = arm == 0 ? left_bars_ : right_bars_;
    auto & values = arm == 0 ? left_value_labels_ : right_value_labels_;
    auto & temperatures = arm == 0 ? left_temperature_labels_ : right_temperature_labels_;
    for (std::size_t joint = 0; joint < kMotorCount; ++joint) {
      const std::size_t index = arm * kMotorCount + joint;
      const bool stale = (joint == 7 && gripper_fresh) ? false :
        (telemetry_valid_[arm] ? !telemetry_fresh :
          std::chrono::duration<double>(now - last_joint_state_).count() >= 0.5);
      const bool temp_fresh = (joint == 7 && gripper_fresh) ? true : temperature_fresh;
      bars[joint]->setTorque(torque_[index], kRatedTorque[joint], kPeakTorque[joint], torque_valid_[index], stale);
      setTextIfChanged(
        values[joint],
        torque_valid_[index] && !stale ?
          QStringLiteral("%1 (%2)").arg(formatTorque(torque_[index]), formatPercent(torque_[index], kPeakTorque[joint])) :
          QStringLiteral("--"));
      setTextIfChanged(
        temperatures[joint],
        temperature_valid_[index] && temp_fresh ?
          formatTemperature(temperature_[index]) : QStringLiteral("--"));
      if (auto * peak_label = observed_peak_labels_[index]) {
        setTextIfChanged(
          peak_label,
          bars[joint]->peakObserved() > 0.0 ?
            QStringLiteral("%1 N·m").arg(bars[joint]->peakObserved(), 0, 'f', 2) : QStringLiteral("--"));
      }
    }
  }
  bars_dirty_ = false;
}

void MotorLoadPanel::updateSourceStatus()
{
  const auto now = std::chrono::steady_clock::now();
  for (std::size_t arm = 0; arm < kArmCount; ++arm) {
    const bool fresh = telemetry_valid_[arm] &&
      std::chrono::duration<double>(now - last_telemetry_[arm]).count() < 0.5;
    const bool temperature_fresh = temperature_telemetry_valid_[arm] &&
      std::chrono::duration<double>(now - last_temperature_telemetry_[arm]).count() < 0.5;
    auto * label = arm == 0 ? left_source_label_ : right_source_label_;
    if (fresh && temperature_fresh) {
      setTextIfChanged(label, trUi("遥测: 扭矩和温度已连接", "Telemetry: Torque & Temp Online"));
      setStyleSheetIfChanged(label, QStringLiteral("color: #166534;"));
    } else if (fresh || temperature_fresh) {
      setTextIfChanged(label, trUi("遥测: 部分在线（等待扭矩或温度）", "Telemetry: Partial (waiting torque/temp)"));
      setStyleSheetIfChanged(label, QStringLiteral("color: #92400e;"));
    } else if (telemetry_valid_[arm] || temperature_telemetry_valid_[arm]) {
      setTextIfChanged(label, trUi("遥测: 已断流，等待恢复", "Telemetry: Lost, waiting"));
      setStyleSheetIfChanged(label, QStringLiteral("color: #991b1b;"));
    } else {
      const bool joint_fresh = last_joint_state_ != std::chrono::steady_clock::time_point{} &&
        std::chrono::duration<double>(now - last_joint_state_).count() < 0.5;
      setTextIfChanged(
        label,
        joint_fresh
          ? trUi("遥测: 未收到，使用 JointState 回退", "Telemetry: None, using JointState fallback")
          : trUi("遥测: 未收到", "Telemetry: Not received"));
      setStyleSheetIfChanged(label, QStringLiteral("color: #92400e;"));
    }
  }
}

void MotorLoadPanel::refreshStatus()
{
  const auto now = std::chrono::steady_clock::now();

  // Enforce 5s safety timeout on recover_pending_ and rearm_pending_.
  for (std::size_t idx = 0; idx < 16; ++idx) {
    if (recover_pending_[idx] &&
        now - recover_started_[idx] >= std::chrono::seconds(5))
    {
      ++recover_generation_[idx];
      recover_pending_[idx] = false;
      const std::size_t arm = idx / kMotorCount;
      if (recover_clients_[arm]) {
        recover_clients_[arm]->prune_pending_requests();
      }
      if (idx % kMotorCount == 7 && gripper_recover_clients_[arm]) {
        gripper_recover_clients_[arm]->prune_pending_requests();
      }
      transient_status_until_ = now + std::chrono::seconds(4);
      setTextIfChanged(
        status_label_,
        trUi("%1J%2：恢复请求超时（5s），请检查服务状态",
             "%1 J%2: Recovery timed out (5s), check service")
          .arg(arm == 0 ? trUi("左臂 ", "Left") : trUi("右臂 ", "Right"))
          .arg(idx % kMotorCount + 1));
      setStyleSheetIfChanged(
        status_label_,
        QStringLiteral("QLabel { color: #991b1b; background: #fee2e2; padding: 6px; border-radius: 4px; }"));
    }
  }
  if ((rearm_pending_[0] || rearm_pending_[1]) &&
      now - rearm_batch_started_ >= std::chrono::seconds(5))
  {
    ++rearm_generation_;
    rearm_pending_[0] = false;
    rearm_pending_[1] = false;
    for (auto & client : recover_clients_) {
      if (client) {
        client->prune_pending_requests();
      }
    }
    transient_status_until_ = now + std::chrono::seconds(5);
    setTextIfChanged(
      status_label_,
      trUi("恢复控制请求超时（5s），正在复查控制器与锁存状态…",
           "Rearm request timed out (5s); checking controller & latch state…"));
    setStyleSheetIfChanged(
      status_label_,
      QStringLiteral("QLabel { color: #991b1b; background: #fee2e2; padding: 6px; border-radius: 4px; }"));
    queryControllerOccupancy();
  }

  if (last_controller_poll_ == std::chrono::steady_clock::time_point{} ||
      now - last_controller_poll_ >= std::chrono::seconds(1))
  {
    queryControllerOccupancy();
  }

  updateBars();
  updateSourceStatus();
  health_dirty_ = false;
  updateMotorHealth();
  updateControllerStatusLabels();
  updateGuardStatus();

  const bool joint_fresh = last_joint_state_ != std::chrono::steady_clock::time_point{} &&
    std::chrono::duration<double>(now - last_joint_state_).count() < 0.5;
  const bool left_fresh = telemetry_valid_[0] &&
    std::chrono::duration<double>(now - last_telemetry_[0]).count() < 0.5;
  const bool right_fresh = telemetry_valid_[1] &&
    std::chrono::duration<double>(now - last_telemetry_[1]).count() < 0.5;
  const bool left_temperature_fresh = temperature_telemetry_valid_[0] &&
    std::chrono::duration<double>(now - last_temperature_telemetry_[0]).count() < 0.5;
  const bool right_temperature_fresh = temperature_telemetry_valid_[1] &&
    std::chrono::duration<double>(now - last_temperature_telemetry_[1]).count() < 0.5;
  if (now >= transient_status_until_) {
    setStyleSheetIfChanged(
      status_label_,
      "QLabel { color: #374151; background: #f3f4f6; padding: 6px; border-radius: 4px; }");
    setTextIfChanged(
      status_label_,
      trUi("JointState: %1 | 左遥测: %2 | 右遥测: %3",
           "JointState: %1 | Left Telemetry: %2 | Right Telemetry: %3")
        .arg(joint_fresh ? trUi("在线", "Online") : trUi("等待", "Waiting"))
        .arg(left_fresh && left_temperature_fresh ? trUi("扭矩+温度在线", "Torque+Temp Online") :
          (left_fresh || left_temperature_fresh ? trUi("部分在线", "Partial") : trUi("等待", "Waiting")))
        .arg(right_fresh && right_temperature_fresh ? trUi("扭矩+温度在线", "Torque+Temp Online") :
          (right_fresh || right_temperature_fresh ? trUi("部分在线", "Partial") : trUi("等待", "Waiting"))));
  }
}

void MotorLoadPanel::resetPeaks()
{
  for (auto * bar : left_bars_) {
    bar->resetPeak();
  }
  for (auto * bar : right_bars_) {
    bar->resetPeak();
  }
  updateBars();
  transient_status_until_ = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  setTextIfChanged(status_label_, trUi("✓ 已清除本次峰值记录", "✓ Session peaks cleared"));
  setStyleSheetIfChanged(
    status_label_,
    QStringLiteral("QLabel { color: #166534; background: #dcfce7; padding: 6px; border-radius: 4px; }"));
}

}  // namespace openarmx_motor_load_panel

PLUGINLIB_EXPORT_CLASS(openarmx_motor_load_panel::MotorLoadPanel, rviz_common::Panel)

namespace openarmx_motor_load_panel {
void MotorLoadPanel::updateGuardStatus()
{
  using Status = openarmx_interfaces::msg::TorqueGuardStatus;
  const auto now = std::chrono::steady_clock::now();
  const char *names_zh[] = {"未启用", "正常", "超限计时", "保护停止中", "保护保持",
                            "等待恢复", "允许新指令", "异常锁定"};
  const char *names_en[] = {"Disabled", "Normal", "Over-limit Timer", "Stopping", "Guard Hold",
                            "Waiting Recovery", "Ready for Commands", "Locked"};
  const char *reasons_zh[] = {"无", "持续扭矩超限", "反馈无效或过期",
      "电机故障或意外失能", "停止超时：未满足停稳条件",
      "任务清理或协调心跳失败", "停止参考越界或无法构造",
      "另一臂联动保护", "参考无效"};
  const char *reasons_en[] = {"None", "Sustained over-torque", "Feedback invalid or stale",
      "Motor fault or unexpected disable", "Stop timeout: settle condition unmet",
      "Cleanup or heartbeat failed", "Stop reference invalid or out of bounds",
      "Linked protection from other arm", "Invalid reference"};
  const auto *names = english_ ? names_en : names_zh;
  const auto *reasons = english_ ? reasons_en : reasons_zh;
  for (size_t arm = 0; arm < 2; ++arm) {
    auto *label = guard_labels_[arm];
    const auto &m = guard_status_[arm];
    QString text = trUi("%1扭矩保护：", "%1 Torque Guard: ")
      .arg(arm == 0 ? trUi("左臂", "Left") : trUi("右臂", "Right"));
    QString color = "#92400e";
    const bool fresh = last_guard_[arm] != std::chrono::steady_clock::time_point{} &&
        std::chrono::duration<double>(now - last_guard_[arm]).count() < .5;
    if (guard_invalid_[arm]) {
      text += trUi("诊断报文无效，保护状态未知，禁止恢复",
                   "Invalid diagnostic packet, guard state unknown, recovery blocked");
      color = "#b91c1c";
    } else if (!fresh) {
      text += trUi("状态未知 / 断流", "Unknown / Stream Lost");
    } else if (m.state > Status::LOCKED) {
      text += trUi("未知状态，禁止恢复", "Unknown state, recovery blocked");
      color = "#b91c1c";
    } else {
      text += QString::fromUtf8(names[m.state]);
      if (m.enabled) {
        text += trUi(" | 触发 %1% / 恢复 < %2%", " | Trip %1% / Release < %2%")
            .arg(m.trip_ratio * 100, 0, 'f', 0).arg(m.release_ratio * 100, 0, 'f', 0);
        if (!m.feedback_valid) {
          text += trUi("；反馈/控制循环异常，禁止恢复", "; feedback/control loop fault, recovery blocked");
          color = "#b91c1c";
        } else if (m.state >= Status::STOPPING && m.state != Status::READY) {
          color = "#b91c1c";
          text += trUi("；禁止运动，解除后仅接收新请求", "; motion blocked, accepts new commands after release");
        } else if (m.state != Status::PENDING) {
          color = "#166534";
        }
      } else {
        color = "#4b5563";
      }
    }
    // Retain the last event even if current feedback becomes invalid or the
    // status stream stops. It must not be mistaken for a current holding claim.
    if (m.event_id) {
      const QString joint = m.trigger_joint >= 1 && m.trigger_joint <= 7
          ? QStringLiteral("J%1").arg(m.trigger_joint)
          : trUi("未知/联动", "Unknown/Linked");
      const QString reason = m.reason < sizeof(reasons_zh) / sizeof(reasons_zh[0])
          ? QString::fromUtf8(reasons[m.reason]) : trUi("未知原因", "Unknown reason");
      text += trUi(
          "\n%1事件 #%2，事件触发关节 %3，触发 %4 N·m；恢复 %5 / %6 s，原因：%7（%8）",
          "\n%1Event #%2, trigger joint %3, torque %4 N·m; recovery %5 / %6 s, reason: %7 (%8)")
          .arg(fresh ? QString() : trUi("最近", "Last "))
          .arg(static_cast<qulonglong>(m.event_id)).arg(joint)
          .arg(m.trigger_torque_nm, 0, 'f', 2).arg(m.recovery_elapsed_s, 0, 'f', 2)
          .arg(m.release_duration_s, 0, 'f', 2).arg(reason).arg(m.reason);
      if (m.reason == 4) {
        text += trUi(
            "；触发关节不一定是未停稳关节，详见驱动 stop detail；禁止自动恢复",
            "; trigger joint may not be the unsettled joint (see driver stop detail); auto-recovery blocked");
      }
    }
    setTextIfChanged(label, text);
    setStyleSheetIfChanged(
      label,
      QString("color:%1;background:#f3f4f6;padding:5px;font-weight:bold;").arg(color));
    QString details;
    for (size_t i = 0; i < 7; ++i) {
      details += trUi(
          "J%1: %2 N·m；参考 %3；触发 %4；恢复 < %5 N·m\n",
          "J%1: %2 N·m; Limit %3; Trip %4; Release < %5 N·m\n")
          .arg(i + 1).arg(m.torque_nm[i], 0, 'f', 2).arg(m.limit_nm[i], 0, 'f', 2)
          .arg(m.limit_nm[i] * m.trip_ratio, 0, 'f', 2)
          .arg(m.limit_nm[i] * m.release_ratio, 0, 'f', 2);
    }
    if (label && label->toolTip() != details) {
      label->setToolTip(details);
    }
    for (size_t i = 0; i < 7; ++i) {
      const std::size_t idx = arm * kMotorCount + i;
      value_guard_highlight_[idx] = fresh && m.enabled && m.trigger_joint == int(i + 1) &&
          m.state >= Status::STOPPING && m.state != Status::READY;
      updateValueLabelStyle(idx);
    }
  }
}
}
