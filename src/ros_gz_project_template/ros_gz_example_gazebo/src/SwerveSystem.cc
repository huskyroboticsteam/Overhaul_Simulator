// We'll use a string and the gzmsg command below for a brief example.
// Remove these includes if your plugin doesn't need them.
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
  using handle_front_right_command = std::function<void(const gz::msgs::Twist &_msg)>;

  std::pair<std::string, bool> board_fetch = _element->Get<std::string>("board_name", "invalid_board");
  if (!board_fetch.second) {
    std::cerr << "Could not fine board! Please define in config" << std::endl;
  }
  std::cout << board_fetch.first << std::endl;

  handle_front_right_command handle_command = std::bind(&SwerveSystem::handle_command, this, std::placeholders::_1, "front_right_wheel_joint", "front_right_steering_joint");

  this->node_.Subscribe("/Direction/", handle_command);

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

  // Update velocity

  // gz::sim::Entity drive_unit_e = this->model.JointByName(_ecm, drive_unit);

  // if (drive_unit_e != ignition::gazebo::v6::kNullEntity) {

  //   auto drive_value = this->motor_name_to_velocity.find(drive_unit);

  //   _ecm.SetComponentData<components::JointForceCmd>(drive_unit_e,
  //   {drive_value->second});
  // }
}

// TODO: To implement better motor control
void SwerveSystem::update_motor_state(gz::sim::EntityComponentManager &_ecm) {
  // for (std::string drive_unit : STEERING_UNITS) {

  //   // Get sim object for drive unit
  //   gz::sim::Entity drive_unit_e = this->model_.JointByName(_ecm, drive_unit);

  //   auto desired_rot = this->motor_name_to_rot.find(drive_unit);

  //   if (drive_unit_e != ignition::gazebo::v6::kNullEntity 
  //       && desired_rot != this->motor_name_to_velocity.end()) {

  //     // If of type steering, perform control loop logic to set direction
  //     ignition::gazebo::v6::components::JointPosition *curr_joint_pos = 
  //       _ecm.Component<components::JointPosition>(drive_unit_e);

  //     if (curr_joint_pos && !curr_joint_pos->Data().empty()) {
  //       double encoder_val = curr_joint_pos->Data()[0];
  //       double target_angle = desired_rot->second;

  //       // Normalize diff to get optimal direction to travel
  //       double angular_dir = std::atan2(sin(encoder_val - target_angle), cos(encoder_val - target_angle));

  //       double desired_vel = PID_P * angular_dir;
  //       desired_vel = desired_vel;

  //       this->motor_name_to_velocity[drive_unit] = desired_vel;
  //     }
  //     else {
  //       _ecm.CreateComponent(drive_unit_e, components::JointPosition());
  //     }
  //   }
  // }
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

void SwerveSystem::handle_command(const gz::msgs::Twist &_msg, std::string _mt, std::string _rot_mt) {

  std::cout << "getting here" << std::endl;
    
  // // If drive request on motor drive unit that does not exist:
  // if (motor_name_to_velocity.find(_mt) == motor_name_to_velocity.end()) 
  //   return;

  // this->motor_name_to_velocity[_mt] = _msg.linear().x();
  // this->motor_name_to_rot[_rot_mt] = _msg.angular().x();
}
}  // namespace ros_gz_example_gazebo
