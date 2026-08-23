#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/actuators.pb.h>
#include <gz/msgs/double.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace auv
{
class ThrusterSystem:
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
      this->jointName = Get<std::string>(_sdf, "joint_name", "propeller_joint");
      this->commandTopic =
          Get<std::string>(_sdf, "command_topic", "/auv/thruster_cmd");
      this->actuatorTopic =
          Get<std::string>(_sdf, "actuator_topic", "");
      this->actuatorIndex =
          std::max(0, Get<int>(_sdf, "actuator_index", 0));

      this->fluidDensity =
          std::max(0.0, Get<double>(_sdf, "fluid_density", 1027.0));
      this->propellerDiameter =
          std::max(1e-6, Get<double>(_sdf, "propeller_diameter", 0.20));
      this->thrustCoefficient =
          Get<double>(_sdf, "thrust_coefficient", 0.004422);

      // Input command is normalized [-1, 1].
      this->maxAngularVelocity =
          std::max(0.0, Get<double>(_sdf, "max_angular_velocity", 200.0));
      this->timeConstant =
          std::max(0.0, Get<double>(_sdf, "time_constant", 0.15));
      this->deadband =
          std::clamp(Get<double>(_sdf, "deadband", 0.02), 0.0, 1.0);
      this->commandTimeout =
          std::max(0.0, Get<double>(_sdf, "command_timeout", 0.5));

      // Thrust direction in the vehicle / base-link frame.
      this->thrustAxis.Set(
          Get<double>(_sdf, "axis_x", 1.0),
          Get<double>(_sdf, "axis_y", 0.0),
          Get<double>(_sdf, "axis_z", 0.0));

      if (this->thrustAxis.Length() < 1e-9)
      {
        std::cerr << "[ThrusterSystem] Invalid zero thrust axis; using +X."
                  << std::endl;
        this->thrustAxis.Set(1, 0, 0);
      }
      this->thrustAxis.Normalize();

      gz::sim::Model model(_entity);

      const auto linkEntity = model.LinkByName(_ecm, this->linkName);
      if (linkEntity == gz::sim::kNullEntity)
      {
        std::cerr << "[ThrusterSystem] Link '" << this->linkName
                  << "' was not found." << std::endl;
        return;
      }

      const auto jointEntity = model.JointByName(_ecm, this->jointName);
      if (jointEntity == gz::sim::kNullEntity)
      {
        std::cerr << "[ThrusterSystem] Joint '" << this->jointName
                  << "' was not found." << std::endl;
        return;
      }

      this->link = gz::sim::Link(linkEntity);
      this->joint = gz::sim::Joint(jointEntity);

      if (!this->node.Subscribe(
              this->commandTopic,
              &ThrusterSystem::OnCommand,
              this))
      {
        std::cerr << "[ThrusterSystem] Failed to subscribe to "
                  << this->commandTopic << std::endl;
        return;
      }

      if (!this->actuatorTopic.empty() &&
          !this->node.Subscribe(
              this->actuatorTopic,
              &ThrusterSystem::OnActuators,
              this))
      {
        std::cerr << "[ThrusterSystem] Failed to subscribe to PX4 actuator "
                  << this->actuatorTopic << std::endl;
        return;
      }

      this->thrustPublisher =
          this->node.Advertise<gz::msgs::Double>("/auv/thruster_thrust");
      this->omegaPublisher =
          this->node.Advertise<gz::msgs::Double>("/auv/propeller_omega");

      this->valid = true;

      std::cout
          << "[ThrusterSystem] link: " << this->linkName << '\n'
          << "[ThrusterSystem] joint: " << this->jointName << '\n'
          << "[ThrusterSystem] command topic: " << this->commandTopic << '\n'
          << "[ThrusterSystem] PX4 actuator topic: "
          << (this->actuatorTopic.empty() ? "disabled" : this->actuatorTopic)
          << '\n'
          << "[ThrusterSystem] command range: [-1, 1]\n"
          << "[ThrusterSystem] max propeller speed [rad/s]: "
          << this->maxAngularVelocity << '\n'
          << "[ThrusterSystem] fluid density [kg/m^3]: "
          << this->fluidDensity << '\n'
          << "[ThrusterSystem] propeller diameter [m]: "
          << this->propellerDiameter << '\n'
          << "[ThrusterSystem] thrust coefficient: "
          << this->thrustCoefficient << '\n'
          << "[ThrusterSystem] thrust axis (link frame): "
          << this->thrustAxis.X() << " "
          << this->thrustAxis.Y() << " "
          << this->thrustAxis.Z()
          << std::endl;
    }

    void PreUpdate(
        const gz::sim::UpdateInfo &_info,
        gz::sim::EntityComponentManager &_ecm) override
    {
      if (_info.paused || !this->valid)
        return;

      const double dt =
          std::max(0.0, std::chrono::duration<double>(_info.dt).count());
      const double simTime =
          std::chrono::duration<double>(_info.simTime).count();

      double normalizedCommand = 0.0;
      double lastCommandTime = -1e9;

      {
        std::lock_guard<std::mutex> lock(this->mutex);
        normalizedCommand = this->command;
        lastCommandTime = this->lastCommandSimTime;
      }

      // The transport callback doesn't receive simulation time, so on receipt
      // we mark a pending command and stamp it here on the simulation thread.
      if (this->newCommand.exchange(false))
      {
        std::lock_guard<std::mutex> lock(this->mutex);
        this->lastCommandSimTime = simTime;
        lastCommandTime = simTime;
        normalizedCommand = this->command;
      }

      // Fail safe to zero if commands stop arriving.
      if (this->commandTimeout > 0.0 &&
          simTime - lastCommandTime > this->commandTimeout)
      {
        normalizedCommand = 0.0;
      }

      normalizedCommand = std::clamp(normalizedCommand, -1.0, 1.0);

      if (std::abs(normalizedCommand) < this->deadband)
        normalizedCommand = 0.0;

      const double targetOmega =
          normalizedCommand * this->maxAngularVelocity;

      // First-order motor / propeller response.
      if (this->timeConstant > 0.0 && dt > 0.0)
      {
        const double alpha =
            std::clamp(dt / this->timeConstant, 0.0, 1.0);
        this->omega += alpha * (targetOmega - this->omega);
      }
      else
      {
        this->omega = targetOmega;
      }

      // Simplified open-water thrust relation:
      //
      // T = rho * Kt * D^4 * omega * |omega|
      //
      // This matches the same basic coefficient form documented by
      // Gazebo's maritime Thruster system.
      const double thrust =
          this->fluidDensity *
          this->thrustCoefficient *
          std::pow(this->propellerDiameter, 4) *
          this->omega *
          std::abs(this->omega);

      // Spin the revolute joint for visual / physical consistency.
      this->joint.SetVelocity(_ecm, {this->omega});

      // Convert vehicle-frame thrust direction into world coordinates.
      const auto pose = this->link.WorldPose(_ecm);
      if (pose)
      {
        const gz::math::Vector3d bodyForce =
            this->thrustAxis * thrust;

        const gz::math::Vector3d worldForce =
            pose->Rot().RotateVector(bodyForce);

        this->link.AddWorldForce(_ecm, worldForce);
      }

      // Publish diagnostics.
      gz::msgs::Double thrustMsg;
      thrustMsg.set_data(thrust);
      this->thrustPublisher.Publish(thrustMsg);

      gz::msgs::Double omegaMsg;
      omegaMsg.set_data(this->omega);
      this->omegaPublisher.Publish(omegaMsg);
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

    void OnCommand(const gz::msgs::Double &_msg)
    {
      std::lock_guard<std::mutex> lock(this->mutex);
      this->command = std::clamp(_msg.data(), -1.0, 1.0);
      this->newCommand.store(true);
    }

    void OnActuators(const gz::msgs::Actuators &_msg)
    {
      if (this->actuatorIndex >= _msg.velocity_size())
        return;

      std::lock_guard<std::mutex> lock(this->mutex);
      this->command = std::clamp(
          _msg.velocity(this->actuatorIndex), -1.0, 1.0);
      this->newCommand.store(true);
    }

  private:
    gz::transport::Node node;
    gz::transport::Node::Publisher thrustPublisher;
    gz::transport::Node::Publisher omegaPublisher;

    gz::sim::Link link;
    gz::sim::Joint joint;

    std::string linkName{"base_link"};
    std::string jointName{"propeller_joint"};
    std::string commandTopic{"/auv/thruster_cmd"};
    std::string actuatorTopic;
    int actuatorIndex{0};

    double fluidDensity{1027.0};
    double propellerDiameter{0.20};
    double thrustCoefficient{0.004422};

    double maxAngularVelocity{200.0};
    double timeConstant{0.15};
    double deadband{0.02};
    double commandTimeout{0.5};

    gz::math::Vector3d thrustAxis{1, 0, 0};

    std::mutex mutex;
    double command{0.0};
    double lastCommandSimTime{-1e9};
    std::atomic<bool> newCommand{false};

    double omega{0.0};
    bool valid{false};
};
}

GZ_ADD_PLUGIN(
    auv::ThrusterSystem,
    gz::sim::System,
    auv::ThrusterSystem::ISystemConfigure,
    auv::ThrusterSystem::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(
    auv::ThrusterSystem,
    "auv::ThrusterSystem")
