#include <chrono>
#include <gz/msgs/odometry.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/transport/Node.hh>

namespace culvert {
class TruthSystem : public gz::sim::System,
                    public gz::sim::ISystemPreUpdate,
                    public gz::sim::ISystemPostUpdate {
 public:
  void PreUpdate(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &ecm) override {
    if (link_.Valid(ecm)) return;
    const auto entity = ecm.EntityByComponents(gz::sim::components::Model(),
                                              gz::sim::components::Name("culvert_robot"));
    if (entity == gz::sim::kNullEntity) return;
    link_ = gz::sim::Link(gz::sim::Model(entity).LinkByName(ecm, "base_link"));
    if (link_.Valid(ecm)) link_.EnableVelocityChecks(ecm);
  }

  void PostUpdate(const gz::sim::UpdateInfo &info,
                  const gz::sim::EntityComponentManager &ecm) override {
    if (info.paused || !link_.Valid(ecm) || info.simTime == last_) return;
    using namespace std::chrono_literals;
    if (info.simTime >= last_ && info.simTime - last_ < 20ms) return;
    const auto pose = link_.WorldPose(ecm);
    const auto linear = link_.WorldLinearVelocity(ecm);
    const auto angular = link_.WorldAngularVelocity(ecm);
    if (!pose || !linear || !angular) return;
    last_ = info.simTime;
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(last_).count();
    gz::msgs::Odometry msg;
    msg.mutable_header()->mutable_stamp()->set_sec(ns / 1000000000);
    msg.mutable_header()->mutable_stamp()->set_nsec(ns % 1000000000);
    fill(msg.mutable_pose()->mutable_position(), pose->Pos());
    const auto &q = pose->Rot();
    auto *orientation = msg.mutable_pose()->mutable_orientation();
    orientation->set_w(q.W());
    orientation->set_x(q.X());
    orientation->set_y(q.Y());
    orientation->set_z(q.Z());
    fill(msg.mutable_twist()->mutable_linear(), q.RotateVectorReverse(*linear));
    fill(msg.mutable_twist()->mutable_angular(), q.RotateVectorReverse(*angular));
    publisher_.Publish(msg);
  }

 private:
  static void fill(gz::msgs::Vector3d *msg, const gz::math::Vector3d &v) {
    msg->set_x(v.X());
    msg->set_y(v.Y());
    msg->set_z(v.Z());
  }
  gz::sim::Link link_;
  std::chrono::steady_clock::duration last_{};
  gz::transport::Node node_;
  gz::transport::Node::Publisher publisher_{
      node_.Advertise<gz::msgs::Odometry>("/s1/gz/truth")};
};
}
GZ_ADD_PLUGIN(culvert::TruthSystem, gz::sim::System,
              culvert::TruthSystem::ISystemPreUpdate, culvert::TruthSystem::ISystemPostUpdate)
