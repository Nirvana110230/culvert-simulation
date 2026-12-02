#include <atomic>
#include <chrono>
#include <map>
#include <set>
#include <string>
#include <utility>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/contacts.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Conversions.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/Light.hh>
#include <gz/sim/components/LightCmd.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace culvert {
namespace sim = gz::sim;
namespace comp = gz::sim::components;

// LightCmd is processed by the server-side sensor renderer as well as the GUI.
// ContactSensorData comes directly from the physics engine. Accumulate every
// step between heartbeats so a brief obstacle impact is not lost.
class InspectionSystem : public sim::System, public sim::ISystemConfigure,
                         public sim::ISystemPreUpdate, public sim::ISystemPostUpdate {
 public:
  void Configure(const sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                 sim::EntityComponentManager &, sim::EventManager &) override {
    model_ = sim::Model(entity);
    node_.Subscribe("/s1/gz/headlights", &InspectionSystem::onLight, this);
    front_pub_ = node_.Advertise<gz::msgs::Boolean>("/s1/gz/headlight_state");
    if (sdf->HasElement("rear_upper_mode")) {
      rear_enabled_ = true;
      upper_.store(modeId(sdf->Get<std::string>("rear_upper_mode")));
      lower_.store(modeId(sdf->Get<std::string>("rear_lower_mode")));
      node_.Subscribe("/s1/gz/rear_upper/mode_cmd", &InspectionSystem::onUpper, this);
      node_.Subscribe("/s1/gz/rear_lower/mode_cmd", &InspectionSystem::onLower, this);
      upper_pub_ = node_.Advertise<gz::msgs::StringMsg>("/s1/gz/rear_upper/mode_state");
      lower_pub_ = node_.Advertise<gz::msgs::StringMsg>("/s1/gz/rear_lower/mode_state");
    }
    contact_pub_ = node_.Advertise<gz::msgs::Contacts>("/s1/gz/robot_contacts");
  }

  void PreUpdate(const sim::UpdateInfo &, sim::EntityComponentManager &ecm) override {
    if (monitored_.empty()) {
      for (const auto link : model_.Links(ecm)) {
        for (const auto col : sim::Link(link).Collisions(ecm)) {
          monitored_[col] = sim::scopedName(col, ecm, "::", false);
          ecm.CreateComponent(col, comp::ContactSensorData());
        }
      }
    }
    if (lamps_.size() < (rear_enabled_ ? 4U : 2U)) {
      const auto base = model_.LinkByName(ecm, "base_link");
      ecm.Each<comp::Light, comp::ParentEntity>([&](const sim::Entity &id, const comp::Light *light,
                                                    const comp::ParentEntity *parent) {
        if (parent->Data() == base && !lamps_.count(id)) {
          const auto name = ecm.Component<comp::Name>(id)->Data();
          lamps_[id] = {name, sim::convert<gz::msgs::Light>(light->Data()), -1};
        }
        return true;
      });
    }
    for (auto &[id, lamp] : lamps_) {
      const int requested = lamp.name == "rear_upper_white" ? upper_.load()==1 :
                            lamp.name == "rear_lower_white" ? lower_.load()==1 : requested_light_.load();
      if (requested < 0 || requested == lamp.command) continue;
      lamp.command = requested;
      auto msg = lamp.original;
      msg.set_is_light_off(requested == 0);
      // Harmonic's light change comparator includes diffuse colour and omits
      // LightOn. Black diffuse makes the ECM transition observable as well.
      if (!requested) {
        msg.mutable_diffuse()->set_r(0);
        msg.mutable_diffuse()->set_g(0);
        msg.mutable_diffuse()->set_b(0);
      }
      msg.set_id(id);
      if (auto *cmd = ecm.Component<comp::LightCmd>(id)) {
        cmd->Data() = msg;
        ecm.SetChanged(id, comp::LightCmd::typeId, sim::ComponentState::OneTimeChange);
      } else {
        ecm.CreateComponent(id, comp::LightCmd(msg));
      }
    }
  }

  void PostUpdate(const sim::UpdateInfo &info, const sim::EntityComponentManager &ecm) override {
    if (info.paused || monitored_.empty()) return;
    for (const auto &[own, ownName] : monitored_) {
      const auto *data = ecm.Component<comp::ContactSensorData>(own);
      if (!data) continue;
      for (const auto &pair : data->Data().contact()) {
        const sim::Entity other = pair.collision2().id();
        if (monitored_.count(other)) continue;
        auto it = other_names_.find(other);
        if (it == other_names_.end()) {
          it = other_names_.emplace(other, sim::scopedName(other, ecm, "::", false)).first;
        }
        const auto &otherName = it->second;
        const bool support = ownName.find("_track::") != std::string::npos &&
            otherName.find("culvert_structure::shell::bed_") != std::string::npos;
        if (support) support_seen_ = true;
        else impacts_.emplace(ownName, otherName);
      }
    }
    using namespace std::chrono_literals;
    if (info.simTime >= last_ && info.simTime - last_ < 50ms) return;
    last_ = info.simTime;
    gz::msgs::Contacts msg;
    const auto n = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    auto *header = msg.mutable_header();
    header->mutable_stamp()->set_sec(n/1000000000);
    header->mutable_stamp()->set_nsec(n%1000000000);
    // Read the Light component updated by the rendering system, independently
    // of the requested command. Never acknowledge a transition before it lands.
    if (info.simTime < last_light_report_ || info.simTime-last_light_report_ >= 100ms) {
      last_light_report_ = info.simTime;
      int front_count = 0, front_on = 0;
      for (const auto &[id,lamp] : lamps_) {
        const auto *state = ecm.Component<comp::Light>(id);
        if (!state) continue;
        const bool on = state->Data().LightOn();
        if (lamp.name == "headlight_0" || lamp.name == "headlight_1") {
          ++front_count;
          front_on += on;
        } else {
          const bool upper = lamp.name == "rear_upper_white";
          const int mode = upper ? upper_.load() : lower_.load();
          if (mode < 0 || on != (mode==1)) continue;
          gz::msgs::StringMsg response;
          *response.mutable_header()->mutable_stamp() = header->stamp();
          response.set_data(mode==1 ? "white" : mode==2 ? "ir" : "off");
          (upper ? upper_pub_ : lower_pub_).Publish(response);
        }
      }
      if (front_count == 2 && (front_on==0 || front_on==2)) {
        gz::msgs::Boolean response;
        *response.mutable_header()->mutable_stamp() = header->stamp();
        response.set_data(front_on==2);
        front_pub_.Publish(response);
      }
    }
    auto *support = header->add_data();
    support->set_key("track_bed_support");
    support->add_value(support_seen_ ? "true" : "false");
    for (const auto &[a,b] : impacts_) {
      auto *pair = msg.add_contact();
      pair->mutable_collision1()->set_name(a);
      pair->mutable_collision2()->set_name(b);
    }
    contact_pub_.Publish(msg);
    impacts_.clear();
    support_seen_ = false;
  }

 private:
  void onLight(const gz::msgs::Boolean &m) { requested_light_.store(m.data()); }
  static int modeId(const std::string &s) {
    return s=="white" ? 1 : s=="ir" ? 2 : s=="off" ? 0 : -1;
  }
  void onUpper(const gz::msgs::StringMsg &m) {
    const auto mode=modeId(m.data());
    if (mode>=0) upper_.store(mode);
  }
  void onLower(const gz::msgs::StringMsg &m) {
    const auto mode=modeId(m.data());
    if (mode>=0) lower_.store(mode);
  }
  struct Lamp { std::string name; gz::msgs::Light original; int command; };
  sim::Model model_{sim::kNullEntity};
  std::map<sim::Entity, Lamp> lamps_;
  std::map<sim::Entity, std::string> monitored_, other_names_;
  std::set<std::pair<std::string, std::string>> impacts_;
  std::atomic_int requested_light_{-1};
  std::atomic_int upper_{1}, lower_{1};
  bool rear_enabled_{false};
  bool support_seen_{false};
  std::chrono::steady_clock::duration last_{}, last_light_report_{};
  gz::transport::Node::Publisher contact_pub_, front_pub_, upper_pub_, lower_pub_;
  gz::transport::Node node_;
};
}
GZ_ADD_PLUGIN(culvert::InspectionSystem, gz::sim::System,
              culvert::InspectionSystem::ISystemConfigure,
              culvert::InspectionSystem::ISystemPreUpdate,
              culvert::InspectionSystem::ISystemPostUpdate)
