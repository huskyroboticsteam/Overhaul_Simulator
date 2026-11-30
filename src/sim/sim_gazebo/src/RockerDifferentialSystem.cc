// Rocker differential for the dy2026 rover.
//
// The rockers are linked to the differential bar by rods with ball joints, a closed loop
// that URDF can't describe, so in the model the two rockers and the bar are independent
// joints. This system restores the coupling: with the bar angle = ratio * rocker angle for
// each rocker, the rockers must satisfy  right = (left_ratio / right_ratio) * left.
//
//  * Rockers: a stiff spring-damper on that mismatch, applied as equal-and-opposite joint
//    torques (the rockers are heavy, so this stays stable at large stiffness).
//  * Bar: light and only along for the ride, so it is velocity-driven to follow the rockers.
//
// SDF parameters (all inside the <plugin> element):
//   <left_joint>, <right_joint>, <bar_joint>   joint names
//   <left_ratio>, <right_ratio>                bar angle per rocker angle
//   <stiffness> [Nm/rad], <damping> [Nm*s/rad] rocker coupling
//   <bar_gain> [1/s]                           bar position tracking gain

#include <memory>
#include <string>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/JointVelocityCmd.hh>

namespace sim_gazebo
{

class RockerDifferentialSystem
  : public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const gz::sim::Entity & _entity,
    const std::shared_ptr<const sdf::Element> & _sdf,
    gz::sim::EntityComponentManager &,
    gz::sim::EventManager &) override
  {
    this->model = gz::sim::Model(_entity);
    this->leftName = _sdf->Get<std::string>("left_joint", "rocker_left_joint").first;
    this->rightName = _sdf->Get<std::string>("right_joint", "rocker_right_joint").first;
    this->barName = _sdf->Get<std::string>("bar_joint", "differential_joint").first;
    this->leftRatio = _sdf->Get<double>("left_ratio", 1.0).first;
    this->rightRatio = _sdf->Get<double>("right_ratio", 1.0).first;
    this->stiffness = _sdf->Get<double>("stiffness", 6000.0).first;
    this->damping = _sdf->Get<double>("damping", 150.0).first;
    this->barGain = _sdf->Get<double>("bar_gain", 50.0).first;
  }

  void PreUpdate(
    const gz::sim::UpdateInfo & _info,
    gz::sim::EntityComponentManager & _ecm) override
  {
    if (_info.paused) {
      return;
    }
    if (!this->Resolve(_ecm)) {
      return;
    }

    double qL, vL, qR, vR, qB, vB;
    if (!State(_ecm, this->left, qL, vL) || !State(_ecm, this->right, qR, vR) ||
      !State(_ecm, this->bar, qB, vB))
    {
      return;  // components appear after the first physics step
    }

    // Rockers: right should equal m * left
    const double m = this->leftRatio / this->rightRatio;
    const double f = this->stiffness * (qR - m * qL) + this->damping * (vR - m * vL);
    _ecm.SetComponentData<gz::sim::components::JointForceCmd>(this->right, {-f});
    _ecm.SetComponentData<gz::sim::components::JointForceCmd>(this->left, {m * f});

    // Bar: follow the average of what each rocker implies
    const double target = 0.5 * (this->leftRatio * qL + this->rightRatio * qR);
    const double targetVel = 0.5 * (this->leftRatio * vL + this->rightRatio * vR);
    _ecm.SetComponentData<gz::sim::components::JointVelocityCmd>(
      this->bar, {targetVel + this->barGain * (target - qB)});
  }

private:
  // Find the joints and make sure physics reports their state
  bool Resolve(gz::sim::EntityComponentManager & _ecm)
  {
    if (this->resolved) {
      return true;
    }
    this->left = this->model.JointByName(_ecm, this->leftName);
    this->right = this->model.JointByName(_ecm, this->rightName);
    this->bar = this->model.JointByName(_ecm, this->barName);
    if (this->left == gz::sim::kNullEntity || this->right == gz::sim::kNullEntity ||
      this->bar == gz::sim::kNullEntity)
    {
      if (!this->warned) {
        ignerr << "RockerDifferentialSystem: joint(s) not found: " << this->leftName << ", "
               << this->rightName << ", " << this->barName << std::endl;
        this->warned = true;
      }
      return false;
    }
    for (auto joint : {this->left, this->right, this->bar}) {
      if (!_ecm.Component<gz::sim::components::JointPosition>(joint)) {
        _ecm.CreateComponent(joint, gz::sim::components::JointPosition());
      }
      if (!_ecm.Component<gz::sim::components::JointVelocity>(joint)) {
        _ecm.CreateComponent(joint, gz::sim::components::JointVelocity());
      }
    }
    this->resolved = true;
    return true;
  }

  static bool State(
    const gz::sim::EntityComponentManager & _ecm, gz::sim::Entity _joint,
    double & _position, double & _velocity)
  {
    auto pos = _ecm.Component<gz::sim::components::JointPosition>(_joint);
    auto vel = _ecm.Component<gz::sim::components::JointVelocity>(_joint);
    if (!pos || !vel || pos->Data().empty() || vel->Data().empty()) {
      return false;
    }
    _position = pos->Data()[0];
    _velocity = vel->Data()[0];
    return true;
  }

  gz::sim::Model model{gz::sim::kNullEntity};
  std::string leftName, rightName, barName;
  gz::sim::Entity left{gz::sim::kNullEntity};
  gz::sim::Entity right{gz::sim::kNullEntity};
  gz::sim::Entity bar{gz::sim::kNullEntity};
  double leftRatio{1.0}, rightRatio{1.0};
  double stiffness{6000.0}, damping{150.0}, barGain{50.0};
  bool resolved{false};
  bool warned{false};
};

}  // namespace sim_gazebo

IGNITION_ADD_PLUGIN(
  sim_gazebo::RockerDifferentialSystem,
  gz::sim::System,
  sim_gazebo::RockerDifferentialSystem::ISystemConfigure,
  sim_gazebo::RockerDifferentialSystem::ISystemPreUpdate)
