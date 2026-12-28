#include "openarmx_jog_interlock/channel.hpp"

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <mutex>
#include <vector>

namespace openarmx_jog_interlock {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

struct Channel::Impl {
  rclcpp::Node& node;
  const std::string side;
  const std::string key;
  rclcpp::Publisher<Pose>::SharedPtr pose;
  rclcpp::Publisher<Grip>::SharedPtr grip;
  std::mutex mutex;
  int fd = -1;
  Source sender = Source::Idle;
  Clock::time_point until{};
  bool interrupted = false;
  // The four-in-one mux republishes the most recent pose once when switching.
  std::array<Pose, 32> sent;
  size_t next = 0;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> observers;

  Impl(rclcpp::Node& n, const std::string& arm, const std::string& topic)
      : node(n), side(arm),
        key("openarmx.jog." + std::to_string(n.get_node_base_interface()->get_context()->get_domain_id()) +
            topic) {}

  ~Impl() {
    if (fd >= 0) close(fd);
  }

  Source activity() const { return (interrupted || Clock::now() < until) ? sender : Source::Idle; }

  // Only resolve a new sender on first receipt, never poll the graph for occupancy.
  template <class Msg>
  void watch(const std::string& topic, const rclcpp::PublisherBase* own = nullptr) {
    using Gid = std::array<uint8_t, RMW_GID_STORAGE_SIZE>;
    struct Sender {
      Gid gid{};
      std::string name;
      Clock::time_point retry{};
    };
    auto cache = std::make_shared<Sender>();
    observers.push_back(node.create_subscription<Msg>(
        topic, rclcpp::QoS(1).best_effort(),
        [this, topic, own, cache](std::shared_ptr<const Msg> msg, const rclcpp::MessageInfo& info) {
          const auto& from = info.get_rmw_message_info().publisher_gid;
          if (own) {
            bool self = false;
            const auto gid = own->get_gid();
            if (rmw_compare_gids_equal(&gid, &from, &self) == RMW_RET_OK && self) return;
          }
          Gid gid;
          std::copy_n(from.data, gid.size(), gid.begin());
          // DDS can deliver samples before ROS knows the publisher's node name.
          // Block immediately but retry identification at a bounded rate.
          if (cache->gid != gid || (cache->name.empty() && Clock::now() >= cache->retry)) {
            cache->gid = gid;
            cache->name.clear();
            cache->retry = Clock::now() + 100ms;
            for (const auto& endpoint : node.get_publishers_info_by_topic(topic)) {
              if (endpoint.endpoint_gid() == gid && endpoint.node_name() != "_NODE_NAME_UNKNOWN_") {
                cache->name = endpoint.node_name();
                break;
              }
            }
          }
          const auto& name = cache->name;
          std::lock_guard<std::mutex> lock(mutex);
          if constexpr (std::is_same_v<Msg, Pose>) {
            const auto last = sent.begin() + std::min(next, sent.size());
            if (name == side + "_controller_mux" && std::find(sent.begin(), last, *msg) != last) return;
          }
          if (name == "web_gui_jog_worker" || name == "vla_jog_worker")
            sender = Source::Web;
          else if (name == "openarmx_cartesian_jog_panel_tf_node" || name == "gripper_panel_node")
            sender = Source::Rviz;
          else if (name != side + "_controller_mux" || Clock::now() >= until)
            sender = Source::Other;
          until = Clock::now() + 300ms;
          if (fd >= 0) interrupted = true;
        }));
  }
};

Channel::Channel(rclcpp::Node& node, const std::string& side, rclcpp::Publisher<Pose>::SharedPtr publisher)
    : impl_(std::make_unique<Impl>(node, side, publisher->get_topic_name())) {
  impl_->pose = std::move(publisher);
  const std::string prefix = side + "_cartesian_controller/";
  impl_->watch<Pose>(impl_->pose->get_topic_name(), impl_->pose.get());
  impl_->watch<geometry_msgs::msg::TwistStamped>(prefix + "target_twist");
  impl_->watch<geometry_msgs::msg::WrenchStamped>(prefix + "target_wrench");
}

Channel::Channel(rclcpp::Node& node, const std::string& side, rclcpp::Publisher<Grip>::SharedPtr publisher)
    : impl_(std::make_unique<Impl>(node, side, std::string(node.get_namespace()) + "/" + side + "_gripper")) {
  impl_->grip = std::move(publisher);
  if (impl_->grip) impl_->watch<Grip>(impl_->grip->get_topic_name(), impl_->grip.get());
}

Channel::~Channel() = default;

Source Channel::activity() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->activity();
}

Source Channel::begin() {
  auto& s = *impl_;
  std::lock_guard<std::mutex> lock(s.mutex);
  const auto active = s.activity();
  if (active != Source::Idle || s.fd >= 0) return active;
  // Atomic first-writer arbitration on the robot host, before DDS can report
  // the first sample. Linux abstract sockets disappear on close/process exit.
  sockaddr_un addr{};
  if (s.key.size() >= sizeof(addr.sun_path)) return Source::Unavailable;
  addr.sun_family = AF_UNIX;
  std::memcpy(addr.sun_path + 1, s.key.data(), s.key.size());
  const int fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0);
  if (fd < 0) return Source::Unavailable;
  if (bind(fd, reinterpret_cast<sockaddr*>(&addr), offsetof(sockaddr_un, sun_path) + 1 + s.key.size()) < 0) {
    const bool busy = errno == EADDRINUSE;
    close(fd);
    return busy ? Source::Local : Source::Unavailable;
  }
  s.fd = fd;
  return Source::Idle;
}

void Channel::end() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->fd >= 0) close(impl_->fd);
  impl_->fd = -1;
  impl_->interrupted = false;
}

bool Channel::publish(const Pose& msg) {
  auto& s = *impl_;
  std::lock_guard<std::mutex> lock(s.mutex);
  if (!s.pose || s.fd < 0 || s.interrupted) return false;
  s.sent[s.next++ % s.sent.size()] = msg;
  s.pose->publish(msg);
  return true;
}

bool Channel::publish(const Grip& msg) {
  auto& s = *impl_;
  std::lock_guard<std::mutex> lock(s.mutex);
  if (!s.grip || s.fd < 0 || s.interrupted) return false;
  s.grip->publish(msg);
  return true;
}
}  // namespace openarmx_jog_interlock
