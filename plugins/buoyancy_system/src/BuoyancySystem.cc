#include <algorithm>
#include <iostream>
#include <memory>
#include <string>

#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <sdf/Element.hh>

namespace auv
{
class BuoyancySystem:
    public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
{
  public:
    void Configure(
        const gz::sim::Entity &_entity,
        const std::shared_ptr<const sdf::Element> &_sdf,
        gz::sim::EntityComponentManager &_ecm,
        gz::sim::EventManager &) override
    {
      this->linkName = Get<std::string>(_sdf, "link_name", "base_link");

      this->fluidDensity =
          std::max(0.0, Get<double>(_sdf, "fluid_density", 1027.0));

      this->volume =
          std::max(0.0, Get<double>(_sdf, "volume", 0.0679998770412));

      this->gravity =
          std::max(0.0, Get<double>(_sdf, "gravity", 9.81));

      this->surfaceZ =
          Get<double>(_sdf, "surface_z", 0.0);

      this->useSurface =
          Get<bool>(_sdf, "use_surface", true);

      this->centerOfBuoyancy = gz::math::Vector3d(
          Get<double>(_sdf, "cob_x", 0.0),
          Get<double>(_sdf, "cob_y", 0.0),
          Get<double>(_sdf, "cob_z", 0.06));

      gz::sim::Model model(_entity);
      const auto linkEntity = model.LinkByName(_ecm, this->linkName);

      if (linkEntity == gz::sim::kNullEntity)
      {
        std::cerr
            << "[BuoyancySystem] Link '" << this->linkName
            << "' was not found." << std::endl;
        return;
      }

      this->link = gz::sim::Link(linkEntity);
      this->valid = true;

      const double force =
          this->fluidDensity * this->volume * this->gravity;

      const double neutralMass =
          this->fluidDensity * this->volume;

      std::cout
          << "[BuoyancySystem] link: " << this->linkName << '\n'
          << "[BuoyancySystem] fluid density [kg/m^3]: "
          << this->fluidDensity << '\n'
          << "[BuoyancySystem] displaced volume [m^3]: "
          << this->volume << '\n'
          << "[BuoyancySystem] neutral displaced mass [kg]: "
          << neutralMass << '\n'
          << "[BuoyancySystem] full buoyancy force [N]: "
          << force << '\n'
          << "[BuoyancySystem] CoB in link frame [m]: "
          << this->centerOfBuoyancy.X() << " "
          << this->centerOfBuoyancy.Y() << " "
          << this->centerOfBuoyancy.Z()
          << std::endl;
    }

    void PreUpdate(
        const gz::sim::UpdateInfo &_info,
        gz::sim::EntityComponentManager &_ecm) override
    {
      if (_info.paused || !this->valid)
        return;

      double immersion = 1.0;

      // Simple surface treatment:
      // fully submerged below surface_z, no buoyancy above it.
      // This is intentionally binary because the plugin does not know
      // the vehicle geometry. For normal submerged AUV operation this
      // remains exactly 1.0.
      if (this->useSurface)
      {
        const auto pose = this->link.WorldPose(_ecm);
        if (pose && pose->Pos().Z() > this->surfaceZ)
          immersion = 0.0;
      }

      if (immersion <= 0.0)
        return;

      const double magnitude =
          this->fluidDensity *
          this->volume *
          this->gravity *
          immersion;

      // Assumes Gazebo world +Z is up and gravity acts in -Z.
      const gz::math::Vector3d force(0.0, 0.0, magnitude);

      // Position is expressed in the link-fixed frame. Applying the
      // buoyant force at CoB naturally produces the restoring moment
      // when CoB and CoM are separated.
      this->link.AddWorldForce(
          _ecm,
          force,
          this->centerOfBuoyancy);
    }

  private:
    template<typename T>
    static T Get(
        const std::shared_ptr<const sdf::Element> &_sdf,
        const std::string &_name,
        const T &_default)
    {
      if (_sdf && _sdf->HasElement(_name))
        return _sdf->Get<T>(_name);
      return _default;
    }

  private:
    gz::sim::Link link;
    std::string linkName{"base_link"};

    double fluidDensity{1027.0};
    double volume{0.0679998770412};
    double gravity{9.81};

    bool useSurface{true};
    double surfaceZ{0.0};

    gz::math::Vector3d centerOfBuoyancy{0.0, 0.0, 0.06};

    bool valid{false};
};
}

GZ_ADD_PLUGIN(
    auv::BuoyancySystem,
    gz::sim::System,
    auv::BuoyancySystem::ISystemConfigure,
    auv::BuoyancySystem::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(
    auv::BuoyancySystem,
    "auv::BuoyancySystem")
