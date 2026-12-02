#include <chrono>
#include <cmath>
#include <memory>
#include <gz/math/Pose3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <sdf/Element.hh>

namespace culvert {
// Only the non-colliding, normal-mapped water skin moves. The channel bed and
// wet contact surfaces belong to the static structure and never move.
class WaterSurface : public gz::sim::System,
                     public gz::sim::ISystemConfigure,
                     public gz::sim::ISystemPreUpdate {
 public:
  void Configure(const gz::sim::Entity &entity,
                 const std::shared_ptr<const sdf::Element> &sdf,
                 gz::sim::EntityComponentManager &,
                 gz::sim::EventManager &) override {
    model_ = gz::sim::Model(entity);
    excursion_ = sdf->Get<double>("excursion_m", 0.018).first;
    frequency_ = sdf->Get<double>("frequency_hz", 0.38).first;
  }
  void PreUpdate(const gz::sim::UpdateInfo &info,
                 gz::sim::EntityComponentManager &ecm) override {
    if (info.paused) return;
    using namespace std::chrono_literals;
    if (info.simTime >= last_ && info.simTime - last_ < 33ms) return;
    last_ = info.simTime;
    const double phase = 6.28318530718 * frequency_ *
                         std::chrono::duration<double>(info.simTime).count();
    model_.SetWorldPoseCmd(ecm, gz::math::Pose3d(
        excursion_ * std::sin(phase), 0.004 * std::sin(phase * 1.37),
        0.00065 * std::sin(phase * 1.83), 0, 0, 0));
  }
 private:
  gz::sim::Model model_;
  std::chrono::steady_clock::duration last_{};
  double excursion_{}, frequency_{};
};
}
GZ_ADD_PLUGIN(culvert::WaterSurface, gz::sim::System,
              culvert::WaterSurface::ISystemConfigure,
              culvert::WaterSurface::ISystemPreUpdate)
