#ifndef FASTRUNNER_SYSTEM_HH_
#define FASTRUNNER_SYSTEM_HH_

#include <chrono>
#include <cstdint>
#include <string>

#include <gz/sim/System.hh>

namespace fastrunner
{
  /// M0 skeleton of the single FastRunner System plugin.
  /// Configure  -> will parse elastic-element / hip-PD params from SDF.
  /// PreUpdate  -> will apply spring, coupling and hip-PD torques.
  /// PostUpdate -> will write CSV logs.
  /// For now each phase only proves it is being called.
  class FastRunnerSystem :
    public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate,
    public gz::sim::ISystemPostUpdate
  {
    public: void Configure(const gz::sim::Entity &_entity,
                           const std::shared_ptr<const sdf::Element> &_sdf,
                           gz::sim::EntityComponentManager &_ecm,
                           gz::sim::EventManager &_eventMgr) override;

    public: void PreUpdate(const gz::sim::UpdateInfo &_info,
                           gz::sim::EntityComponentManager &_ecm) override;

    public: void PostUpdate(const gz::sim::UpdateInfo &_info,
                            const gz::sim::EntityComponentManager &_ecm) override;

    private: std::string greeting{"hello"};
    private: uint64_t printEvery{1000};
    private: uint64_t preCalls{0};
    private: uint64_t postCalls{0};
  };
}

#endif
