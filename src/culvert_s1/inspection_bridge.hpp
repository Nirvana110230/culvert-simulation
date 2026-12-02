#pragma once
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <mutex>
#include <optional>
#include <shared_mutex>
#include <stdexcept>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/contacts.pb.h>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/image.pb.h>
#include <gz/msgs/model.pb.h>
#include <gz/transport/Node.hh>
#include <nlohmann/json.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

// This adapter is constructed only for Realistic worlds. Its transforms come
// from the inspection joints, without subscribing to the evaluation truth.
class InspectionBridge {
  using Json = nlohmann::json;
  using Transform = geometry_msgs::msg::TransformStamped;
 public:
  InspectionBridge(rclcpp::Node &node, const Json &cfg)
      : cfg_(cfg), tf_(node), yaw_(gz_.Advertise<gz::msgs::Double>("/s1/gz/ptz_yaw")),
        pitch_(gz_.Advertise<gz::msgs::Double>("/s1/gz/ptz_pitch")),
        lamps_(gz_.Advertise<gz::msgs::Boolean>("/s1/gz/headlights")) {
    const auto qos = rclcpp::QoS(12).reliable();
    if (cfg_.value("render_cameras", true)) {
      image_ = node.create_publisher<sensor_msgs::msg::Image>("/s1/inspection/image", qos);
      camera_info_ = node.create_publisher<sensor_msgs::msg::CameraInfo>("/s1/inspection/camera_info", qos);
      if (!gz_.Subscribe("/s1/gz/inspection_image", &InspectionBridge::onImage, this))
        throw std::runtime_error("inspection camera subscription failed");
    }
    joints_ = node.create_publisher<sensor_msgs::msg::JointState>("/s1/inspection/joint_states", qos);
    contacts_ = node.create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/s1/eval/contacts", qos);
    front_state_ = node.create_publisher<std_msgs::msg::Bool>("/s1/headlights/state", rclcpp::QoS(1).transient_local());
    commands_ = node.create_subscription<geometry_msgs::msg::Vector3>("/s1/inspection/command", 1,
        [this](geometry_msgs::msg::Vector3::ConstSharedPtr m) {
          if (std::isfinite(m->x) && std::isfinite(m->y))
            target_ = std::array<double,2>{limit("yaw_limits", m->x), limit("pitch_limits", m->y)};
          send();
        });
    enable_ = node.create_subscription<std_msgs::msg::Bool>("/s1/headlights/enable", 1,
        [this](std_msgs::msg::Bool::ConstSharedPtr m) { lamp_target_ = m->data; send(); });
    timer_ = node.create_wall_timer(std::chrono::milliseconds(250), [this] { send(); });
    if (!gz_.Subscribe("/s1/gz/headlight_state", &InspectionBridge::onFrontState, this) ||
        !gz_.Subscribe("/s1/gz/inspection_joints", &InspectionBridge::onJoints, this) ||
        !gz_.Subscribe("/s1/gz/robot_contacts", &InspectionBridge::onContacts, this))
      throw std::runtime_error("inspection Gazebo subscription failed");
  }

  ~InspectionBridge() {
    stopping_.store(true);
    for (const char *topic : {"/s1/gz/inspection_image", "/s1/gz/inspection_joints",
                              "/s1/gz/robot_contacts", "/s1/gz/headlight_state"})
      gz_.Unsubscribe(topic);
    const std::unique_lock drain(callbacks_);
  }

  // Use the bridge's single transient-local /tf_static publisher. Multiple
  // static broadcasters from the same ROS node can shadow one another in bags.
  Transform opticalFrame() const {
    constexpr double half_pi = 1.5707963267948966;
    return frame(builtin_interfaces::msg::Time{}, "sim_ptz_pitch", "sim_ptz_optical", cfg_.at("camera_offset"),
                 -half_pi, 0, -half_pi);
  }

 private:
  static builtin_interfaces::msg::Time stamp(const gz::msgs::Header &header) {
    builtin_interfaces::msg::Time time;
    time.sec = header.stamp().sec();
    time.nanosec = header.stamp().nsec();
    return time;
  }

  static Transform frame(const builtin_interfaces::msg::Time &t, const char *parent,
                         const char *child, const Json &pos, double roll, double pitch,
                         double yaw) {
    Transform out;
    out.header.stamp = t;
    out.header.frame_id = parent;
    out.child_frame_id = child;
    out.transform.translation.x = pos.at(0);
    out.transform.translation.y = pos.at(1);
    out.transform.translation.z = pos.at(2);
    tf2::Quaternion q;
    q.setRPY(roll, pitch, yaw);
    out.transform.rotation.x = q.x();
    out.transform.rotation.y = q.y();
    out.transform.rotation.z = q.z();
    out.transform.rotation.w = q.w();
    return out;
  }

  double limit(const char *key, double value) const {
    const auto &bounds = cfg_.at(key);
    return std::clamp(value, bounds.at(0).get<double>(), bounds.at(1).get<double>());
  }

  void send() {
    if (target_) {
      gz::msgs::Double value;
      value.set_data((*target_)[0]); yaw_.Publish(value);
      value.set_data((*target_)[1]); pitch_.Publish(value);
    }
    if (lamp_target_.has_value()) {
      gz::msgs::Boolean value;
      value.set_data(*lamp_target_);
      lamps_.Publish(value);
    }
  }

  void onJoints(const gz::msgs::Model &state) {
    const std::shared_lock lock(callbacks_);
    if (stopping_.load() || !rclcpp::ok()) return;
    std::optional<double> yaw, pitch;
    for (const auto &joint : state.joint()) {
      if (!joint.has_axis1()) continue;
      if (joint.name() == "ptz_yaw") yaw = joint.axis1().position();
      if (joint.name() == "ptz_pitch") pitch = joint.axis1().position();
    }
    if (!yaw || !pitch) return;
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = stamp(state.header());
    msg.name = {"ptz_yaw", "ptz_pitch"};
    msg.position = {*yaw, *pitch};
    joints_->publish(msg);
    const auto &t = msg.header.stamp;
    tf_.sendTransform(std::vector<Transform>{
        frame(t, "sim_base_link", "sim_ptz_yaw", cfg_.at("yaw_origin"), 0, 0, *yaw),
        frame(t, "sim_ptz_yaw", "sim_ptz_pitch", cfg_.at("pitch_origin"), 0, -*pitch, 0)});
  }

  void onImage(const gz::msgs::Image &input) {
    const std::shared_lock lock(callbacks_);
    if (stopping_.load() || !rclcpp::ok()) return;
    if (input.pixel_format_type() != gz::msgs::PixelFormatType::RGB_INT8 ||
        input.data().size() != size_t(input.step())*input.height()) return;
    sensor_msgs::msg::Image msg;
    msg.header.stamp = stamp(input.header());
    msg.header.frame_id = "sim_ptz_optical";
    msg.encoding = "rgb8";
    msg.width = input.width();
    msg.height = input.height();
    msg.step = input.step();
    msg.data.assign(input.data().begin(), input.data().end());
    sensor_msgs::msg::CameraInfo info;
    info.header = msg.header;
    info.width = msg.width;
    info.height = msg.height;
    const double hfov = cfg_.at("camera").at("horizontal_fov");
    const double f = msg.width/(2*std::tan(hfov/2));
    const double cx = (msg.width-1)*.5, cy = (msg.height-1)*.5;
    info.distortion_model = "plumb_bob";
    info.d.assign(5,0);
    info.k = {f,0,cx, 0,f,cy, 0,0,1};
    info.r = {1,0,0, 0,1,0, 0,0,1};
    info.p = {f,0,cx,0, 0,f,cy,0, 0,0,1,0};
    camera_info_->publish(info);
    image_->publish(std::move(msg));
  }

  void onContacts(const gz::msgs::Contacts &input) {
    const std::shared_lock lock(callbacks_);
    if (stopping_.load() || !rclcpp::ok()) return;
    diagnostic_msgs::msg::DiagnosticArray msg;
    msg.header.stamp = stamp(input.header());
    auto &status = msg.status.emplace_back();
    status.name = "robot_external_contacts";
    status.hardware_id = "culvert_robot";
    bool support = false;
    for (const auto &key : input.header().data())
      if (key.key() == "track_bed_support" && key.value_size()) support = key.value(0) == "true";
    status.level = support ? status.OK : status.STALE;
    status.message = support ? "track/bed contact confirmed" : "track/bed support unconfirmed";
    for (const auto &pair : input.contact()) {
      auto &entry = status.values.emplace_back();
      entry.key = pair.collision1().name();
      entry.value = pair.collision2().name();
    }
    contacts_->publish(msg);
  }
  void onFrontState(const gz::msgs::Boolean &input) {
    const std::shared_lock lock(callbacks_);
    if (stopping_.load() || !rclcpp::ok()) return;
    std_msgs::msg::Bool msg;
    msg.data=input.data();
    front_state_->publish(msg);
  }

  const Json cfg_;
  tf2_ros::TransformBroadcaster tf_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joints_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr contacts_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr front_state_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr commands_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::optional<std::array<double,2>> target_;
  std::optional<bool> lamp_target_;
  std::shared_mutex callbacks_;
  std::atomic_bool stopping_{false};
  gz::transport::Node gz_;
  gz::transport::Node::Publisher yaw_, pitch_, lamps_;
};
