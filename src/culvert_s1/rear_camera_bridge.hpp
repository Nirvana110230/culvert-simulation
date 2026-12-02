#pragma once
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <mutex>
#include <shared_mutex>
#include <string>
#include <vector>
#include <gz/msgs/image.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/transport/Node.hh>
#include <nlohmann/json.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>

class RearCameraBridge {
  using Json = nlohmann::json;
  using Image = sensor_msgs::msg::Image;
  using State = diagnostic_msgs::msg::DiagnosticArray;
 public:
  RearCameraBridge(rclcpp::Node &node, const Json &cfg, const std::string &level)
      : label_("rear_"+level), topic_("/s1/gz/"+label_), ir_(cfg.at("ir")),
        command_(gz_.Advertise<gz::msgs::StringMsg>(topic_+"/mode_cmd")) {
    const auto root = "/s1/rear/"+level;
    const auto qos = rclcpp::QoS(6).reliable();
    image_ = node.create_publisher<Image>(root+"/image",qos);
    info_ = node.create_publisher<sensor_msgs::msg::CameraInfo>(root+"/camera_info",qos);
    mode_pub_ = node.create_publisher<std_msgs::msg::String>(root+"/mode",rclcpp::QoS(1).transient_local());
    status_pub_ = node.create_publisher<State>(root+"/status",qos);
    mode_sub_ = node.create_subscription<std_msgs::msg::String>(root+"/mode_cmd",1,
        [this](std_msgs::msg::String::ConstSharedPtr msg) {
          if (valid(msg->data)) { target_ = msg->data; sendTarget(); }
        });
    const auto &k=cfg.at("intrinsics");
    const double fx=k.at("fx"), fy=k.at("fy"), cx=k.at("cx"), cy=k.at("cy");
    calibration_.width=k.at("width");
    calibration_.height=k.at("height");
    calibration_.distortion_model="plumb_bob";
    calibration_.d.assign(5,0.);
    calibration_.k={fx,0,cx, 0,fy,cy, 0,0,1};
    calibration_.r={1,0,0, 0,1,0, 0,0,1};
    calibration_.p={fx,0,cx,0, 0,fy,cy,0, 0,0,1,0};
    if (!gz_.Subscribe(topic_+"/rgb",&RearCameraBridge::rgb,this) ||
        !gz_.Subscribe(topic_+"/mode_state",&RearCameraBridge::state,this))
      throw std::runtime_error("rear camera subscription failed: "+label_);
    timer_=node.create_wall_timer(std::chrono::milliseconds(100),[this] {
      sendTarget();
      bool wantDepth;
      { const std::lock_guard lock(mode_mu_); wantDepth=mode_=="ir"; }
      if (wantDepth && !depth_subscribed_)
        depth_subscribed_=gz_.Subscribe(topic_+"/depth",&RearCameraBridge::depth,this);
      else if (!wantDepth && depth_subscribed_) {
        gz_.Unsubscribe(topic_+"/depth");
        depth_subscribed_=false;
      }
    });
  }

  ~RearCameraBridge() {
    stopping_.store(true);
    gz_.Unsubscribe(topic_+"/rgb");
    gz_.Unsubscribe(topic_+"/mode_state");
    if (depth_subscribed_) gz_.Unsubscribe(topic_+"/depth");
    const std::unique_lock drain(callbacks_);
  }

 private:
  static bool valid(const std::string &s) { return s=="off" || s=="white" || s=="ir"; }
  static uint64_t ns(const gz::msgs::Header &h) {
    return uint64_t(h.stamp().sec())*1000000000ULL+h.stamp().nsec();
  }
  static builtin_interfaces::msg::Time stamp(const gz::msgs::Header &h) {
    builtin_interfaces::msg::Time t;
    t.sec=h.stamp().sec();
    t.nanosec=h.stamp().nsec();
    return t;
  }
  void sendTarget() {
    if (target_.empty()) return;
    gz::msgs::StringMsg cmd;
    cmd.set_data(target_);
    command_.Publish(cmd);
  }

  void state(const gz::msgs::StringMsg &m) {
    const std::shared_lock lock(callbacks_);
    if (stopping_ || !rclcpp::ok() || !valid(m.data())) return;
    {
      const std::lock_guard guard(mode_mu_);
      if (mode_!=m.data()) { mode_=m.data(); since_=ns(m.header()); }
    }
    std_msgs::msg::String msg;
    msg.data=m.data();
    mode_pub_->publish(msg);
    State status;
    status.header.stamp=stamp(m.header());
    auto &s=status.status.emplace_back();
    s.name=label_;
    s.hardware_id="DS-2CD3T86FWDV3-LS";
    s.message="simulated white emitter state applied";
    for (const auto &kv : {std::make_pair(std::string("mode"),m.data()),
                           std::make_pair(std::string("white_light_on"),std::string(m.data()=="white"?"true":"false"))}) {
      auto &entry=s.values.emplace_back();
      entry.key=kv.first;
      entry.value=kv.second;
    }
    status_pub_->publish(status);
  }

  bool accepts(const gz::msgs::Image &im, bool infrared) {
    const std::lock_guard guard(mode_mu_);
    return !mode_.empty() && (mode_=="ir")==infrared && ns(im.header())>=since_ &&
           im.width()==calibration_.width && im.height()==calibration_.height;
  }

  void publish(const gz::msgs::Image &input, Image &&out) {
    out.header.stamp=stamp(input.header());
    out.header.frame_id="sim_"+label_+"_optical";
    out.width=input.width();
    out.height=input.height();
    auto info=calibration_;
    info.header=out.header;
    info_->publish(info);
    image_->publish(std::move(out));
  }

  void rgb(const gz::msgs::Image &input) {
    const std::shared_lock lock(callbacks_);
    if (stopping_ || !rclcpp::ok() || !accepts(input,false) ||
        input.pixel_format_type()!=gz::msgs::PixelFormatType::RGB_INT8 ||
        input.data().size()!=size_t(input.step())*input.height()) return;
    Image out;
    out.encoding="rgb8";
    out.step=input.step();
    out.data.assign(input.data().begin(),input.data().end());
    publish(input,std::move(out));
  }

  void depth(const gz::msgs::Image &input) {
    const std::shared_lock lock(callbacks_);
    if (stopping_ || !rclcpp::ok() || !accepts(input,true) ||
        input.pixel_format_type()!=gz::msgs::PixelFormatType::R_FLOAT32 ||
        input.step()!=input.width()*sizeof(float) ||
        input.data().size()!=size_t(input.step())*input.height()) return;
    // Gazebo reports axial metres. Reconstruct ray distance and a local surface
    // normal from the depth gradients. No RGB image, visible light, or truth is used.
    const unsigned w=input.width(), h=input.height();
    std::vector<float> z(size_t(w)*h);
    std::memcpy(z.data(),input.data().data(),input.data().size());
    const double range=ir_.at("range"), scale=ir_.at("distance_scale_m");
    const double exposure=ir_.at("exposure"), rho=ir_.at("diffuse_reflectance");
    const double beam=ir_.at("beam_exponent"), air=ir_.at("air_attenuation_per_m");
    const auto &k=calibration_.k;
    auto slope=[](float d,float neighbor) {
      const double delta=neighbor-d;
      return std::isfinite(delta) && std::abs(delta)<.10+.03*d ? delta : 0.;
    };
    Image out;
    out.encoding="mono8";
    out.step=w;
    out.data.resize(z.size());
    for (unsigned y=0;y<h;++y) {
      for (unsigned x=0;x<w;++x) {
        const auto i=size_t(y)*w+x;
        const double d=z[i], nx=(x-k[2])/k[0], ny=(y-k[5])/k[4];
        const double ray=std::sqrt(1+nx*nx+ny*ny), distance=d*ray;
        if (!std::isfinite(distance) || d<=0 || distance>=range) continue;
        const double du=x+1<w ? slope(d,z[i+1]) : -slope(d,z[i-1]);
        const double dv=y+1<h ? slope(d,z[i+w]) : -slope(d,z[i-w]);
        const double a=k[0]*du, b=k[4]*dv, c=d+nx*a+ny*b;
        const double incidence=std::min(1.,d/(ray*std::sqrt(a*a+b*b+c*c)));
        const double intensity=exposure*rho*incidence*std::pow(1/ray,beam)*
            std::exp(-2*air*distance)/(1+distance*distance/(scale*scale));
        out.data[i]=static_cast<uint8_t>(std::round(255*(-std::expm1(-intensity))));
      }
    }
    if (accepts(input,true)) publish(input,std::move(out));
  }

  const std::string label_,topic_;
  const Json ir_;
  sensor_msgs::msg::CameraInfo calibration_;
  std::string mode_,target_;
  uint64_t since_{};
  std::mutex mode_mu_;
  bool depth_subscribed_{};
  std::shared_mutex callbacks_;
  std::atomic_bool stopping_{false};
  rclcpp::Publisher<Image>::SharedPtr image_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_pub_;
  rclcpp::Publisher<State>::SharedPtr status_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  gz::transport::Node gz_;
  gz::transport::Node::Publisher command_;
};
