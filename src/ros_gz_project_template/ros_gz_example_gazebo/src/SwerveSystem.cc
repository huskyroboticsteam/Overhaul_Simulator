// Swerve System
// This emulates the motors at the level of the CAN board node in the main
// rover codebase
#include <string>
#include <gz/common/Console.hh>

// This header is required to register plugins. It's good practice to place it
// in the cc file, like it's done here.
#include <gz/plugin/Register.hh>

// Don't forget to include the plugin's header.
#include "ros_gz_example_gazebo/SwerveSystem.hh"

// This is required to register the plugin. Make sure the interfaces match
// what's in the header.
IGNITION_ADD_PLUGIN(
    ros_gz_example_gazebo::SwerveSystem,
    gz::sim::System,
    ros_gz_example_gazebo::SwerveSystem::ISystemConfigure,
    ros_gz_example_gazebo::SwerveSystem::ISystemPreUpdate,
    ros_gz_example_gazebo::SwerveSystem::ISystemUpdate,
    ros_gz_example_gazebo::SwerveSystem::ISystemPostUpdate
)

using namespace std::placeholders;

namespace ros_gz_example_gazebo 
{


void SwerveSystem::Configure(const gz::sim::Entity &_entity,
                const std::shared_ptr<const sdf::Element> &_element,
                gz::sim::EntityComponentManager &_ecm,
                gz::sim::EventManager &_eventManager)
{
  std::cout << "ros_gz_example_gaebo::SwerveSystem::Configure on entity: " << _entity << std::endl;

  // The subscribe function requires a ref to this own object as handle_command is non static
  // and thus requires to be tied to an object
  using handle_front_right_command = std::function<void(const gz::msgs::Double &_msg)>;

  // <board_name> name of the board, this enables this node to scan for
  // "/board/" + <board_name> + "/power"
  // "/board/" + <board_name> + "/position"
  // and handle the setting accordingly
  std::pair<std::string, bool> board_fetch = _element->Get<std::string>("board_name", "invalid_board");
  if (!board_fetch.second) {
    std::cerr << "Could not fine board! Please define in config" << std::endl;
  }
  handle_front_right_command handle_command = std::bind(&SwerveSystem::handle_command_position, this, std::placeholders::_1);
  this->node_.Subscribe("/board/" + board_fetch.first + "/power", handle_command);

  std::pair<std::string, bool> sim_joint_name = _element->Get<std::string>("joint_name", "invalid_joint");
  if (!sim_joint_name.second) {
    std::cerr << "Could not fine board! Please define in config" << std::endl;
  }
  this->gz_joint_name = sim_joint_name.first;

  this->model_ = gz::sim::Model(_entity);

}

void SwerveSystem::PreUpdate(const gz::sim::UpdateInfo &_info,
                           gz::sim::EntityComponentManager &_ecm)
{
  if (!_info.paused && _info.iterations % 1000 == 0)
  {
    igndbg << "ros_gz_example_gazebo::SwerveSystem::PreUpdate" << std::endl;
  }

  // Motor control refresh
    if (divider_accum >= 1 / CONTROL_LOOP_SPEED) {
      divider_accum = 0;
    this->update_motor_state(_ecm);
  }
  else {
    divider_accum += std::chrono::duration<double>(_info.dt).count();
  }

  gz::sim::Entity drive_unit_e = this->model_.JointByName(_ecm, this->gz_joint_name);

  if (drive_unit_e != ignition::gazebo::v6::kNullEntity) {

    double drive_value = this->velocity;

    _ecm.SetComponentData<components::JointForceCmd>(drive_unit_e,
    {drive_value});
  }
}

// TODO: To implement better motor control
void SwerveSystem::update_motor_state(gz::sim::EntityComponentManager &_ecm) {

  // Get sim object for drive unit
  gz::sim::Entity drive_unit_e = this->model_.JointByName(_ecm, this->gz_joint_name);

  if (drive_unit_e != ignition::gazebo::v6::kNullEntity) {

    // If of type steering, perform control loop logic to set direction
    ignition::gazebo::v6::components::JointPosition *curr_joint_pos = 
      _ecm.Component<components::JointPosition>(drive_unit_e);

    if (curr_joint_pos && !curr_joint_pos->Data().empty()) {
      double encoder_val = curr_joint_pos->Data()[0];
      double target_angle = this->position;

      // Normalize diff to get optimal direction to travel
      double angular_dir = std::atan2(sin(encoder_val - target_angle), cos(encoder_val - target_angle));

      double desired_vel = PID_P * angular_dir;
      desired_vel = desired_vel;

      this->velocity = desired_vel;
    }
    else {
      _ecm.CreateComponent(drive_unit_e, components::JointPosition());
    }
  }
}

void SwerveSystem::Update(const gz::sim::UpdateInfo &_info,
                        gz::sim::EntityComponentManager &_ecm)
{
  if (!_info.paused && _info.iterations % 1000 == 0)
  {
    igndbg << "ros_gz_example_gazebo::SwerveSystem::Update" << std::endl;
  }
}

void SwerveSystem::PostUpdate(const gz::sim::UpdateInfo &_info,
                            const gz::sim::EntityComponentManager &_ecm) 
{
  if (!_info.paused && _info.iterations % 1000 == 0)
  {
    igndbg << "ros_gz_example_gazebo::SwerveSystem::PostUpdate" << std::endl;
  }
}

void SwerveSystem::handle_command_position(const gz::msgs::Double &_msg) {

  std::cout << "getting here" << std::endl;
    
  // // If drive request on motor drive unit that does not exist:
  this->position = _msg.data();
}

void SwerveSystem::handle_command_velocity(const gz::msgs::Double &_msg) {

  std::cout << "getting here" << std::endl;
    
  // // If drive request on motor drive unit that does not exist:
  this->velocity = _msg.data();
}
}  // namespace ros_gz_example_gazebo
