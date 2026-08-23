#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <random>
#include <string>

#include <gz/msgs/vector3d.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace auv
{
class OceanCurrentWorldSystem:
    public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
{
  public:
    void Configure(const gz::sim::Entity &,
                   const std::shared_ptr<const sdf::Element> &_sdf,
                   gz::sim::EntityComponentManager &,
                   gz::sim::EventManager &) override
    {
      this->topic = Get<std::string>(_sdf, "topic", "/ocean_current");
      this->meanX = Get<double>(_sdf, "velocity_x", 0.5);
      this->meanY = Get<double>(_sdf, "velocity_y", 0.0);
      this->meanZ = Get<double>(_sdf, "velocity_z", 0.0);
      this->publishRate = std::max(0.1, Get<double>(_sdf, "publish_rate", 10.0));

      this->tau = std::max(0.0, Get<double>(_sdf, "noise_tau", 20.0));
      this->sigmaX = std::max(0.0, Get<double>(_sdf, "noise_sigma_x", 0.0));
      this->sigmaY = std::max(0.0, Get<double>(_sdf, "noise_sigma_y", 0.0));
      this->sigmaZ = std::max(0.0, Get<double>(_sdf, "noise_sigma_z", 0.0));

      this->tideAmpX = Get<double>(_sdf, "tide_amplitude_x", 0.0);
      this->tideAmpY = Get<double>(_sdf, "tide_amplitude_y", 0.0);
      this->tideAmpZ = Get<double>(_sdf, "tide_amplitude_z", 0.0);
      this->tidePeriod = std::max(0.0, Get<double>(_sdf, "tide_period", 0.0));
      this->tidePhase = Get<double>(_sdf, "tide_phase", 0.0);

      const int seed = Get<int>(_sdf, "random_seed", 42);
      this->rng.seed(seed);
      this->publisher = this->node.Advertise<gz::msgs::Vector3d>(this->topic);

      std::cout << "[OceanCurrentWorldSystem] topic: " << this->topic << '\n'
                << "[OceanCurrentWorldSystem] mean current [m/s]: "
                << this->meanX << " " << this->meanY << " " << this->meanZ << '\n'
                << "[OceanCurrentWorldSystem] publish rate [Hz]: " << this->publishRate
                << std::endl;
    }

    void PreUpdate(const gz::sim::UpdateInfo &_info,
                   gz::sim::EntityComponentManager &) override
    {
      if (_info.paused)
        return;

      const double simTime = std::chrono::duration<double>(_info.simTime).count();
      const double dt = std::max(0.0, std::chrono::duration<double>(_info.dt).count());
      this->UpdateGaussMarkov(dt);

      constexpr double kPi = 3.14159265358979323846;
      const double tidal = (this->tidePeriod > 0.0)
          ? std::sin(2.0 * kPi * simTime / this->tidePeriod + this->tidePhase)
          : 0.0;

      const double currentX = this->meanX + this->noiseX + this->tideAmpX * tidal;
      const double currentY = this->meanY + this->noiseY + this->tideAmpY * tidal;
      const double currentZ = this->meanZ + this->noiseZ + this->tideAmpZ * tidal;

      const double period = 1.0 / this->publishRate;
      if (simTime - this->lastPublishTime + 1e-12 < period)
        return;

      this->lastPublishTime = simTime;
      gz::msgs::Vector3d msg;
      msg.set_x(currentX);
      msg.set_y(currentY);
      msg.set_z(currentZ);
      this->publisher.Publish(msg);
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

    void UpdateGaussMarkov(double _dt)
    {
      if (_dt <= 0.0 || this->tau <= 0.0)
        return;
      const double a = std::exp(-_dt / this->tau);
      const double s = std::sqrt(std::max(0.0, 1.0 - a*a));
      this->noiseX = a*this->noiseX + this->sigmaX*s*this->normal(this->rng);
      this->noiseY = a*this->noiseY + this->sigmaY*s*this->normal(this->rng);
      this->noiseZ = a*this->noiseZ + this->sigmaZ*s*this->normal(this->rng);
    }

    gz::transport::Node node;
    gz::transport::Node::Publisher publisher;
    std::string topic{"/ocean_current"};
    double meanX{0.5}, meanY{0.0}, meanZ{0.0};
    double publishRate{10.0}, lastPublishTime{-1e9};
    double tau{20.0}, sigmaX{0.0}, sigmaY{0.0}, sigmaZ{0.0};
    double noiseX{0.0}, noiseY{0.0}, noiseZ{0.0};
    double tideAmpX{0.0}, tideAmpY{0.0}, tideAmpZ{0.0};
    double tidePeriod{0.0}, tidePhase{0.0};
    std::mt19937 rng;
    std::normal_distribution<double> normal{0.0, 1.0};
};
}

GZ_ADD_PLUGIN(auv::OceanCurrentWorldSystem,
              gz::sim::System,
              auv::OceanCurrentWorldSystem::ISystemConfigure,
              auv::OceanCurrentWorldSystem::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(auv::OceanCurrentWorldSystem,
                    "auv::OceanCurrentWorldSystem")
