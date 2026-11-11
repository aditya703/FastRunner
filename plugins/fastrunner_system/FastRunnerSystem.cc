#include "FastRunnerSystem.hh"

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Util.hh>

GZ_ADD_PLUGIN(
    fastrunner::FastRunnerSystem,
    gz::sim::System,
    fastrunner::FastRunnerSystem::ISystemConfigure,
    fastrunner::FastRunnerSystem::ISystemPreUpdate,
    fastrunner::FastRunnerSystem::ISystemPostUpdate)

using namespace fastrunner;

static double toSec(const std::chrono::steady_clock::duration &_d)
{
  return std::chrono::duration<double>(_d).count();
}

void FastRunnerSystem::Configure(const gz::sim::Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    gz::sim::EntityComponentManager &_ecm,
    gz::sim::EventManager &/*_eventMgr*/)
{
  // Reading params from <plugin> is the mechanism every spring/tendon will use,
  // so prove it works now rather than at M2.
  this->greeting = _sdf->Get<std::string>("greeting", this->greeting).first;
  this->printEvery = _sdf->Get<uint64_t>("print_every", this->printEvery).first;
  if (this->printEvery == 0)
    this->printEvery = 1;

  gzmsg << "[FastRunnerSystem] Configure: " << this->greeting
        << " | attached to entity " << _entity
        << " (" << gz::sim::scopedName(_entity, _ecm) << ")"
        << " | print_every=" << this->printEvery << std::endl;
}

void FastRunnerSystem::PreUpdate(const gz::sim::UpdateInfo &_info,
    gz::sim::EntityComponentManager &/*_ecm*/)
{
  if (_info.paused)
    return;
  ++this->preCalls;
}

void FastRunnerSystem::PostUpdate(const gz::sim::UpdateInfo &_info,
    const gz::sim::EntityComponentManager &/*_ecm*/)
{
  if (_info.paused)
    return;
  ++this->postCalls;

  if (_info.iterations % this->printEvery == 0)
  {
    gzmsg << "[FastRunnerSystem] it=" << _info.iterations
          << " t_sim=" << toSec(_info.simTime) << " s"
          << " dt=" << toSec(_info.dt) * 1e3 << " ms"
          << " pre=" << this->preCalls << " post=" << this->postCalls
          << std::endl;
  }
}
