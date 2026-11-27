// AchillesCoupling: closes a kinematic loop with a stiff spring-damper.
//
// gz-sim's DART engine only builds kinematic trees: a joint whose child link
// already has a parent is dropped. This System pins a point on one link to a
// point on another by applying equal and opposite forces each step:
//
//   F = k * (p_b - p_a) + c * (v_b - v_a)      applied +F on link_a at point_a,
//                                              -F on link_b at point_b
//
// Points are given in each link's own frame. Attach it to the model:
//
//   <plugin filename="AchillesCoupling" name="fastrunner::AchillesCoupling">
//     <link_a>achilles</link_a>  <point_a>0.654 0 0</point_a>
//     <link_b>foot</link_b>      <point_b>-0.040 0 -0.020</point_b>
//     <stiffness>5e4</stiffness> <!-- N/m -->
//     <damping>50</damping>      <!-- N*s/m -->
//     <print_every>0</print_every> <!-- steps between gap printouts; 0 = off -->
//   </plugin>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Pose.hh>

#include <memory>
#include <string>

namespace fastrunner
{
class AchillesCoupling : public gz::sim::System,
                         public gz::sim::ISystemConfigure,
                         public gz::sim::ISystemPreUpdate
{
public:
  void Configure(const gz::sim::Entity &_entity,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &_ecm,
                 gz::sim::EventManager &) override
  {
    gz::sim::Model model(_entity);
    if (!model.Valid(_ecm))
    {
      gzerr << "[AchillesCoupling] must be attached to a model.\n";
      return;
    }

    const auto nameA = _sdf->Get<std::string>("link_a", "achilles").first;
    const auto nameB = _sdf->Get<std::string>("link_b", "foot").first;
    this->pointA = _sdf->Get<gz::math::Vector3d>("point_a", {}).first;
    this->pointB = _sdf->Get<gz::math::Vector3d>("point_b", {}).first;
    this->k = _sdf->Get<double>("stiffness", 5e4).first;
    this->c = _sdf->Get<double>("damping", 50.0).first;
    this->printEvery = _sdf->Get<int>("print_every", 0).first;

    this->linkA = gz::sim::Link(model.LinkByName(_ecm, nameA));
    this->linkB = gz::sim::Link(model.LinkByName(_ecm, nameB));
    if (!this->linkA.Valid(_ecm) || !this->linkB.Valid(_ecm))
    {
      gzerr << "[AchillesCoupling] links [" << nameA << "] and/or [" << nameB
            << "] not found in model [" << model.Name(_ecm) << "].\n";
      return;
    }

    // Ask the physics system to report world poses and velocities.
    for (auto *link : {&this->linkA, &this->linkB})
    {
      gz::sim::enableComponent<gz::sim::components::WorldPose>(
          _ecm, link->Entity());
      link->EnableVelocityChecks(_ecm, true);
    }

    this->ready = true;
    gzmsg << "[AchillesCoupling] " << nameA << " " << this->pointA << " <-> "
          << nameB << " " << this->pointB << ", k=" << this->k
          << " N/m, c=" << this->c << " N*s/m\n";
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info,
                 gz::sim::EntityComponentManager &_ecm) override
  {
    if (!this->ready || _info.paused)
      return;

    // Compose the pose chain rather than reading the WorldPose component: that
    // component is still zero on the first step, which would give a huge kick.
    const gz::math::Pose3d poseA = gz::sim::worldPose(this->linkA.Entity(), _ecm);
    const gz::math::Pose3d poseB = gz::sim::worldPose(this->linkB.Entity(), _ecm);

    const gz::math::Vector3d pA = poseA.CoordPositionAdd(this->pointA);
    const gz::math::Vector3d pB = poseB.CoordPositionAdd(this->pointB);

    // Velocities are zero until the physics system has run one step.
    const auto vA = this->linkA.WorldLinearVelocity(_ecm, this->pointA);
    const auto vB = this->linkB.WorldLinearVelocity(_ecm, this->pointB);
    gz::math::Vector3d dv;
    if (vA && vB)
      dv = *vB - *vA;

    const gz::math::Vector3d gap = pB - pA;
    const gz::math::Vector3d force = this->k * gap + this->c * dv;

    this->linkA.AddWorldWrench(_ecm, force, gz::math::Vector3d::Zero,
                               this->pointA);
    this->linkB.AddWorldWrench(_ecm, -force, gz::math::Vector3d::Zero,
                               this->pointB);

    if (this->printEvery > 0 && _info.iterations % this->printEvery == 0)
    {
      gzmsg << "[AchillesCoupling] t=" << std::chrono::duration<double>(
                   _info.simTime).count()
            << " s  gap=" << gap.Length() * 1000.0 << " mm  |F|="
            << force.Length() << " N\n";
    }
  }

private:
  gz::sim::Link linkA{gz::sim::kNullEntity};
  gz::sim::Link linkB{gz::sim::kNullEntity};
  gz::math::Vector3d pointA, pointB;
  double k{5e4};
  double c{50.0};
  int printEvery{0};
  bool ready{false};
};
}  // namespace fastrunner

GZ_ADD_PLUGIN(fastrunner::AchillesCoupling, gz::sim::System,
              fastrunner::AchillesCoupling::ISystemConfigure,
              fastrunner::AchillesCoupling::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(fastrunner::AchillesCoupling, "fastrunner::AchillesCoupling")
