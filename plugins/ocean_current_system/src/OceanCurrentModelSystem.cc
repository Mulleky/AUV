#include <algorithm>
#include <cmath>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>

#include <gz/math/Vector3.hh>
#include <gz/msgs/vector3d.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace auv
{
class OceanCurrentModelSystem:
    public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
{
  public:
    void Configure(const gz::sim::Entity &_entity,
                   const std::shared_ptr<const sdf::Element> &_sdf,
                   gz::sim::EntityComponentManager &_ecm,
                   gz::sim::EventManager &) override
    {
      this->topic = Get<std::string>(_sdf, "topic", "/ocean_current");
      this->linkName = Get<std::string>(_sdf, "link_name", "base_link");
      this->rho = std::max(0.0, Get<double>(_sdf, "fluid_density", 1027.0));
      this->cdAreaX = std::max(0.0, Get<double>(_sdf, "cd_area_x", 0.08));
      this->cdAreaY = std::max(0.0, Get<double>(_sdf, "cd_area_y", 0.30));
      this->cdAreaZ = std::max(0.0, Get<double>(_sdf, "cd_area_z", 0.30));
      this->maxForce = std::max(0.0, Get<double>(_sdf, "max_force", 5000.0));

      gz::sim::Model model(_entity);
      const auto linkEntity = model.LinkByName(_ecm, this->linkName);
      if (linkEntity == gz::sim::kNullEntity)
      {
        std::cerr << "[OceanCurrentModelSystem] Link '" << this->linkName
                  << "' was not found." << std::endl;
        return;
      }

      this->link = gz::sim::Link(linkEntity);
      this->link.EnableVelocityChecks(_ecm, true);
      this->valid = true;

      if (!this->node.Subscribe(this->topic,
                                &OceanCurrentModelSystem::OnCurrent,
                                this))
      {
        std::cerr << "[OceanCurrentModelSystem] Failed to subscribe to "
                  << this->topic << std::endl;
      }

      std::cout << "[OceanCurrentModelSystem] link: " << this->linkName << '\n'
                << "[OceanCurrentModelSystem] topic: " << this->topic << '\n'
                << "[OceanCurrentModelSystem] Cd*A xyz [m^2]: "
                << this->cdAreaX << " " << this->cdAreaY << " " << this->cdAreaZ
                << std::endl;
    }

    void PreUpdate(const gz::sim::UpdateInfo &_info,
                   gz::sim::EntityComponentManager &_ecm) override
    {
      if (_info.paused || !this->valid)
        return;

      const auto velocityOpt = this->link.WorldLinearVelocity(_ecm);
      if (!velocityOpt)
        return;

      gz::math::Vector3d current;
      {
        std::lock_guard<std::mutex> lock(this->mutex);
        current = this->currentVelocity;
      }

      const gz::math::Vector3d relative = current - *velocityOpt;
      gz::math::Vector3d force(
          Drag(relative.X(), this->cdAreaX),
          Drag(relative.Y(), this->cdAreaY),
          Drag(relative.Z(), this->cdAreaZ));

      if (this->maxForce > 0.0)
      {
        force.X(std::clamp(force.X(), -this->maxForce, this->maxForce));
        force.Y(std::clamp(force.Y(), -this->maxForce, this->maxForce));
        force.Z(std::clamp(force.Z(), -this->maxForce, this->maxForce));
      }
      this->link.AddWorldForce(_ecm, force);
    }

  private:
    template<typename T>
    static T Get(const std::shared_ptr<const sdf::Element> &_sdf,
                 const std::string &_name,
                 const T &_default)
    {
      if (_sdf && _sdf->HasElement(_name))
        return _sdf->Get<T>(_name);
      return _default;
    }

    double Drag(double _v, double _cdArea) const
    {
      return 0.5 * this->rho * _cdArea * std::abs(_v) * _v;
    }

    void OnCurrent(const gz::msgs::Vector3d &_msg)
    {
      std::lock_guard<std::mutex> lock(this->mutex);
      this->currentVelocity.Set(_msg.x(), _msg.y(), _msg.z());
    }

    gz::transport::Node node;
    gz::sim::Link link;
    std::string topic{"/ocean_current"};
    std::string linkName{"base_link"};
    double rho{1027.0};
    double cdAreaX{0.08}, cdAreaY{0.30}, cdAreaZ{0.30};
    double maxForce{5000.0};
    std::mutex mutex;
    gz::math::Vector3d currentVelocity{0,0,0};
    bool valid{false};
};
}

GZ_ADD_PLUGIN(auv::OceanCurrentModelSystem,
              gz::sim::System,
              auv::OceanCurrentModelSystem::ISystemConfigure,
              auv::OceanCurrentModelSystem::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(auv::OceanCurrentModelSystem,
                    "auv::OceanCurrentModelSystem")
