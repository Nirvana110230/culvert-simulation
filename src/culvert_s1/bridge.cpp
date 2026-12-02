#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <random>
#include <shared_mutex>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include <gz/msgs/clock.pb.h>
#include <gz/msgs/image.pb.h>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/laserscan.pb.h>
#include <gz/msgs/odometry.pb.h>
#include <gz/msgs/twist.pb.h>
#include <gz/transport/Node.hh>
#include <nlohmann/json.hpp>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include "inspection_bridge.hpp"
#include "rear_camera_bridge.hpp"

namespace {
using namespace std::chrono_literals;
using Json = nlohmann::json;
using Scan = livox_ros_driver2::msg::CustomMsg;
constexpr uint64_t NsPerSecond = 1000000000;
constexpr double Pi = 3.14159265358979323846;

template<class T>
void vector3(T &to, const gz::msgs::Vector3d &from) {
  to.x = from.x();
  to.y = from.y();
  to.z = from.z();
}

uint64_t ns(const gz::msgs::Time &stamp) {
  return uint64_t(stamp.sec()) * NsPerSecond + stamp.nsec();
}

builtin_interfaces::msg::Time rosTime(uint64_t n) {
  builtin_interfaces::msg::Time stamp;
  stamp.sec = n / NsPerSecond;
  stamp.nanosec = n % NsPerSecond;
  return stamp;
}

geometry_msgs::msg::Quaternion rotation(double r, double p, double y) {
  geometry_msgs::msg::Quaternion q;
  const auto cr = std::cos(r/2), cp = std::cos(p/2), cy = std::cos(y/2);
  const auto sr = std::sin(r/2), sp = std::sin(p/2), sy = std::sin(y/2);
  q.w = cr*cp*cy + sr*sp*sy;
  q.x = sr*cp*cy - cr*sp*sy;
  q.y = cr*sp*cy + sr*cp*sy;
  q.z = cr*cp*sy - sr*sp*cy;
  return q;
}

class Bridge : public rclcpp::Node {
 public:
  explicit Bridge(const Json &cfg)
      : Node("culvert_s1_bridge"), cfg_(cfg), lidar_(cfg.at("lidar")),
        imu_cfg_(cfg.at("imu")), camera_(cfg.at("camera")),
        scan_rng_(cfg.at("seed").get<uint32_t>()), imu_rng_(scan_rng_()), image_rng_(scan_rng_()) {
    const auto reliable = rclcpp::QoS(12).reliable();
    clock_ = create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
    livox_ = create_publisher<Scan>("/s1/livox/custom", reliable);
    cloud_ = create_publisher<sensor_msgs::msg::PointCloud2>("/s1/livox/points", reliable);
    imu_ = create_publisher<sensor_msgs::msg::Imu>("/s1/imu", rclcpp::QoS(160).reliable());
    image_ = create_publisher<sensor_msgs::msg::Image>("/s1/camera/image", reliable);
    cam_info_ = create_publisher<sensor_msgs::msg::CameraInfo>("/s1/camera/camera_info", reliable);
    truth_ = create_publisher<nav_msgs::msg::Odometry>("/s1/eval/truth", reliable);
    odom_ = create_publisher<nav_msgs::msg::Odometry>("/s1/track/odom", reliable);
    cmd_ = gz_.Advertise<gz::msgs::Twist>("/s1/gz/cmd_vel");
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "/s1/control/cmd_vel", rclcpp::QoS(1), [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {
          const auto &robot = cfg_.at("robot");
          const double max_v = robot.at("maximum_speed");
          const double max_w = robot.at("maximum_yaw_rate");
          const double v = std::isfinite(m->linear.x) ? std::clamp(m->linear.x, -max_v, max_v) : 0;
          const double w = std::isfinite(m->angular.z) ? std::clamp(m->angular.z, -max_w, max_w) : 0;
          command_.mutable_linear()->set_x(v);
          command_.mutable_angular()->set_z(w);
          last_command_ = std::chrono::steady_clock::now();
        });
    timer_ = create_wall_timer(40ms, [this] {
      if (std::chrono::steady_clock::now() - last_command_ > 450ms) command_.Clear();
      cmd_.Publish(command_);
    });
    if (cfg.contains("inspection"))
      inspection_ = std::make_unique<InspectionBridge>(*this, cfg.at("inspection"));
    if (cfg.contains("inspection") && cfg.at("inspection").contains("rear") &&
        cfg.at("inspection").value("render_cameras", true)) {
      for (const auto name : {"upper","lower"})
        rear_.push_back(std::make_unique<RearCameraBridge>(*this,cfg.at("inspection").at("rear"),name));
    }
    sendStaticFrames();
    if (!gz_.Subscribe("/world/culvert/clock", &Bridge::onClock, this) ||
        !gz_.Subscribe("/s1/gz/lidar_depth", &Bridge::onScan, this) ||
        !gz_.Subscribe("/s1/gz/imu", &Bridge::onImu, this) ||
        !gz_.Subscribe("/s1/gz/image", &Bridge::onImage, this) ||
        !gz_.Subscribe("/s1/gz/truth", &Bridge::onTruth, this) ||
        !gz_.Subscribe("/s1/gz/track_odom", &Bridge::onOdom, this)) {
      throw std::runtime_error("Gazebo Transport subscription failed");
    }
  }

  ~Bridge() override {
    stopping_.store(true);
    for (const char *topic : {"/world/culvert/clock", "/s1/gz/lidar_depth", "/s1/gz/imu",
                              "/s1/gz/image", "/s1/gz/truth", "/s1/gz/track_odom"}) {
      gz_.Unsubscribe(topic);
    }
    const std::unique_lock drain(callbacks_);
  }

 private:
  void sendStaticFrames() {
    static_tf_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
    std::vector<geometry_msgs::msg::TransformStamped> transforms;
    std::vector<std::string> children{"sim_livox", "sim_imu", "sim_camera_optical"};
    for (const auto name : {"sim_rear_upper_optical", "sim_rear_lower_optical"})
      if (cfg_.at("frames").contains(name)) children.emplace_back(name);
    for (const auto &child : children) {
      const auto xyzrpy = cfg_.at("frames").at(child).get<std::array<double, 6>>();
      geometry_msgs::msg::TransformStamped transform;
      transform.header.frame_id = "sim_base_link";
      transform.child_frame_id = child;
      transform.transform.translation.x = xyzrpy[0];
      transform.transform.translation.y = xyzrpy[1];
      transform.transform.translation.z = xyzrpy[2];
      transform.transform.rotation = rotation(xyzrpy[3], xyzrpy[4], xyzrpy[5]);
      transforms.push_back(transform);
    }
    if (inspection_) transforms.push_back(inspection_->opticalFrame());
    static_tf_->sendTransform(transforms);
  }

  void onClock(const gz::msgs::Clock &input) {
    const std::shared_lock lock(callbacks_);
    if (stopping_.load() || !rclcpp::ok()) return;
    const auto now = ns(input.sim());
    if (now >= last_clock_ && now - last_clock_ < 4000000) return;
    last_clock_ = now;
    rosgraph_msgs::msg::Clock msg;
    msg.clock = rosTime(now);
    clock_->publish(msg);
  }

  void onScan(const gz::msgs::LaserScan &input) {
    const std::shared_lock lock(callbacks_);
    if (stopping_.load() || !rclcpp::ok()) return;
    const auto now = ns(input.header().stamp());
    const int slices = lidar_.at("subframes");
    const auto interval = NsPerSecond / (10 * slices);
    const int width = input.count(), height = input.vertical_count();
    if (width < 2 || height < 2 || input.ranges_size() != width * height) return;
    if (scan_slices_ > 0 && (now <= last_slice_ || now - last_slice_ > interval + 2000000)) {
      scan_slices_ = 0;
      scan_.points.clear();
    }
    if (scan_slices_ == 0) {
      scan_.timebase = now;
      scan_.header.stamp = rosTime(now);
      scan_.header.frame_id = "sim_livox";
    }
    last_slice_ = now;
    const double noise = lidar_.at("noise_m");
    const double drop = lidar_.at("drop_probability");
    // A reserved renderer intensity identifies the nearest water surface. Solid
    // returns near the floor are retained. Synthetic settings have no field calibration.
    const double waterDrop = lidar_.value("water_drop", 0.0);
    const double waterNoise = lidar_.value("water_noise", 0.0);
    const bool materialResponse = (waterDrop > 0 || waterNoise > 0) &&
        input.intensities_size() == input.ranges_size();
    const int target = std::min(width * height, lidar_.at("points_per_sec").get<int>()/(10*slices));
    const double phase = double(now) / NsPerSecond;
    std::vector<bool> visited(width*height);
    std::uniform_real_distribution<double> uniform(0, 1);
    uint64_t j = 0;
    for (int chosen = 0; chosen < target && j < uint64_t(target)*8; ++j) {
      // Four angular bands sweep in azimuth and elevation with incommensurate phases.
      // The range and XYZ always come from the same Gazebo snapshot.
      const double k = j / 4.0;
      const double az = k*.6180339887498949 + phase*1.41421356237 + (j%4)*.25;
      const int col = std::min(width-1, int((az - std::floor(az)) * width));
      const double elevation = .5 + .47 * std::sin(k*2.39996322973 + phase*12.173 + (j%4)*1.12);
      const int row = std::clamp(int(elevation * height), 0, height-1);
      const int index = row*width + col;
      if (visited[index]) continue;
      visited[index] = true;
      ++chosen;
      const double distance = input.ranges(index);
      if (!std::isfinite(distance) || distance < input.range_min() ||
          distance >= input.range_max() || uniform(scan_rng_) < drop) continue;
      const bool water = materialResponse && std::abs(input.intensities(index) - 937.) < .5;
      if (water && waterDrop > 0 && uniform(scan_rng_) < waterDrop) continue;
      double d = distance + noise*normal_(scan_rng_);
      if (water && waterNoise > 0) d += waterNoise * normal_(scan_rng_);
      if (d < input.range_min() || d >= input.range_max()) continue;
      const double yaw = input.angle_min() + col*input.angle_step();
      const double pitch = input.vertical_angle_min() + row*input.vertical_angle_step();
      auto &point = scan_.points.emplace_back();
      point.x = d*std::cos(pitch)*std::cos(yaw);
      point.y = d*std::cos(pitch)*std::sin(yaw);
      point.z = d*std::sin(pitch);
      point.offset_time = now - scan_.timebase;
      point.line = j % 4;
      point.tag = 0x10;
      point.reflectivity = std::clamp(int(75/(1+.08*d*d)), 1, 255);
    }
    if (++scan_slices_ == slices) {
      if (!scan_.points.empty()) publishScan();
      scan_slices_ = 0;
      scan_.points.clear();
    }
  }

  void publishScan() {
    const auto leading = scan_.points.front().offset_time;
    if (leading) {
      scan_.timebase += leading;
      scan_.header.stamp = rosTime(scan_.timebase);
      for (auto &point : scan_.points) point.offset_time -= leading;
    }
    scan_.point_num = scan_.points.size();
    livox_->publish(scan_);
    sensor_msgs::msg::PointCloud2 msg;
    msg.header = scan_.header;
    sensor_msgs::PointCloud2Modifier modifier(msg);
    using F = sensor_msgs::msg::PointField;
    modifier.setPointCloud2Fields(6, "x", 1, F::FLOAT32, "y", 1, F::FLOAT32,
        "z", 1, F::FLOAT32, "intensity", 1, F::FLOAT32, "offset_time", 1, F::UINT32,
        "line", 1, F::UINT8);
    modifier.resize(scan_.points.size());
    msg.is_dense = true;
    sensor_msgs::PointCloud2Iterator<float> x(msg, "x"), y(msg, "y"), z(msg, "z"), i(msg, "intensity");
    sensor_msgs::PointCloud2Iterator<uint32_t> time(msg, "offset_time");
    sensor_msgs::PointCloud2Iterator<uint8_t> line(msg, "line");
    for (const auto &point : scan_.points) {
      *x = point.x; *y = point.y; *z = point.z;
      *i = point.reflectivity; *time = point.offset_time; *line = point.line;
      ++x; ++y; ++z; ++i; ++time; ++line;
    }
    cloud_->publish(std::move(msg));
  }

  void onImu(const gz::msgs::IMU &input) {
    const std::shared_lock lock(callbacks_);
    if (stopping_.load() || !rclcpp::ok()) return;
    const auto now = ns(input.header().stamp());
    double dt = last_imu_ && now > last_imu_ ? (now - last_imu_) / double(NsPerSecond) : 0;
    last_imu_ = now;
    sensor_msgs::msg::Imu msg;
    msg.header.stamp = rosTime(now);
    msg.header.frame_id = "sim_imu";
    msg.orientation_covariance[0] = -1;
    vector3(msg.linear_acceleration, input.linear_acceleration());
    vector3(msg.angular_velocity, input.angular_velocity());
    const double acc_noise = imu_cfg_.at("acc_noise"), gyro_noise = imu_cfg_.at("gyro_noise");
    std::array<double *, 3> a{&msg.linear_acceleration.x, &msg.linear_acceleration.y,
                              &msg.linear_acceleration.z};
    std::array<double *, 3> g{&msg.angular_velocity.x, &msg.angular_velocity.y, &msg.angular_velocity.z};
    const double ba = imu_cfg_.at("acc_bias"), bg = imu_cfg_.at("gyro_bias");
    const double wa = imu_cfg_.at("acc_walk"), wg = imu_cfg_.at("gyro_walk");
    for (int i = 0; i < 3; ++i) {
      acc_bias_[i] += wa*std::sqrt(dt)*imu_normal_(imu_rng_);
      gyro_bias_[i] += wg*std::sqrt(dt)*imu_normal_(imu_rng_);
      *a[i] += (i%2 ? -ba : ba) + acc_bias_[i] + acc_noise*imu_normal_(imu_rng_);
      *g[i] += (i%2 ? -bg : bg) + gyro_bias_[i] + gyro_noise*imu_normal_(imu_rng_);
      msg.linear_acceleration_covariance[4*i] = acc_noise*acc_noise;
      msg.angular_velocity_covariance[4*i] = gyro_noise*gyro_noise;
    }
    imu_->publish(msg);
  }

  void onImage(const gz::msgs::Image &input) {
    const std::shared_lock lock(callbacks_);
    if (stopping_.load() || !rclcpp::ok()) return;
    if (input.pixel_format_type() != gz::msgs::PixelFormatType::RGB_INT8 ||
        input.data().size() != size_t(input.step())*input.height() ||
        input.width() != camera_.at("width").get<unsigned>() ||
        input.height() != camera_.at("height").get<unsigned>()) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "unexpected Gazebo image format");
      return;
    }
    sensor_msgs::msg::Image msg;
    msg.header.stamp = rosTime(ns(input.header().stamp()));
    msg.header.frame_id = "sim_camera_optical";
    msg.encoding = "rgb8";
    msg.width = input.width();
    msg.height = input.height();
    msg.step = input.step();
    msg.data.assign(input.data().begin(), input.data().end());
    const double gain = camera_.at("gain"), noise = camera_.at("noise");
    if (gain != 1.0 || noise != 0.0) {
      // One sampled readout term per pixel, shared across RGB channels.
      for (unsigned y = 0; y < msg.height; ++y) {
        for (unsigned x = 0; x < msg.width; ++x) {
          const double n = noise*image_normal_(image_rng_);
          for (unsigned c = 0; c < 3; ++c) {
            auto &pixel = msg.data[y*msg.step+3*x+c];
            pixel = std::clamp(int(std::lround(gain*pixel+n)), 0, 255);
          }
        }
      }
    }
    sensor_msgs::msg::CameraInfo info;
    info.header = msg.header;
    info.width = msg.width;
    info.height = msg.height;
    info.distortion_model = "plumb_bob";
    info.d.assign(5, 0);
    const double fx = camera_.at("fx"), fy = camera_.at("fy"), cx = camera_.at("cx"), cy = camera_.at("cy");
    info.k = {fx, 0, cx, 0, fy, cy, 0, 0, 1};
    info.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    info.p = {fx, 0, cx, 0, 0, fy, cy, 0, 0, 0, 1, 0};
    cam_info_->publish(info);
    image_->publish(std::move(msg));
  }

  nav_msgs::msg::Odometry odometry(const gz::msgs::Odometry &msg, const char *frame) {
    nav_msgs::msg::Odometry out;
    out.header.stamp = rosTime(ns(msg.header().stamp()));
    out.header.frame_id = frame;
    out.child_frame_id = "sim_base_link";
    vector3(out.pose.pose.position, msg.pose().position());
    const auto &q = msg.pose().orientation();
    out.pose.pose.orientation.x = q.x();
    out.pose.pose.orientation.y = q.y();
    out.pose.pose.orientation.z = q.z();
    out.pose.pose.orientation.w = q.w();
    vector3(out.twist.twist.linear, msg.twist().linear());
    vector3(out.twist.twist.angular, msg.twist().angular());
    return out;
  }

  void onTruth(const gz::msgs::Odometry &msg) {
    const std::shared_lock lock(callbacks_);
    if (!stopping_.load() && rclcpp::ok()) truth_->publish(odometry(msg, "sim_world"));
  }
  void onOdom(const gz::msgs::Odometry &msg) {
    const std::shared_lock lock(callbacks_);
    if (!stopping_.load() && rclcpp::ok()) odom_->publish(odometry(msg, "sim_track_odom"));
  }

  const Json cfg_, lidar_, imu_cfg_, camera_;
  std::mt19937 scan_rng_, imu_rng_, image_rng_;
  std::normal_distribution<double> normal_, imu_normal_, image_normal_;
  std::array<double, 3> acc_bias_{}, gyro_bias_{};
  uint64_t last_slice_{}, last_imu_{}, last_clock_{};
  int scan_slices_{};
  Scan scan_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_;
  rclcpp::Publisher<Scan>::SharedPtr livox_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr cam_info_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr truth_, odom_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;
  std::unique_ptr<InspectionBridge> inspection_;
  std::vector<std::unique_ptr<RearCameraBridge>> rear_;
  gz::msgs::Twist command_;
  std::chrono::steady_clock::time_point last_command_{};
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  gz::transport::Node::Publisher cmd_;
  std::shared_mutex callbacks_;
  std::atomic_bool stopping_{false};
  // Destroy subscriptions before the ROS publishers and callback state.
  gz::transport::Node gz_;
};
}

int main(int argc, char **argv) {
  if (argc != 2) {
    std::fprintf(stderr, "usage: sensor_bridge RESOLVED_JSON\n");
    return 2;
  }
  try {
    std::ifstream stream(argv[1]);
    const auto cfg = Json::parse(stream);
    rclcpp::init(0, nullptr);
    rclcpp::spin(std::make_shared<Bridge>(cfg));
    rclcpp::shutdown();
  } catch (const std::exception &exc) {
    std::fprintf(stderr, "%s\n", exc.what());
    return 1;
  }
}
