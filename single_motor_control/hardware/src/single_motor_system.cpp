#include "single_motor_control/single_motor_system.hpp"
#include "pluginlib/class_list_macros.hpp"
#include <rclcpp/rclcpp.hpp>
#include <cmath>

namespace single_motor_control
{

hardware_interface::CallbackReturn SingleMotorHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info)
      != CallbackReturn::SUCCESS)
  {
    return CallbackReturn::ERROR;
  }

  // Read parameters
  device_    = info_.hardware_parameters.at("device");
  baud_rate_ = std::stoi(info_.hardware_parameters.at("baud_rate"));
  joint_name_ = info_.joints[0].name;

  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SingleMotorHardware::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  try {
    comms_.connect(device_, baud_rate_, 1000);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(
      rclcpp::get_logger("SingleMotorHardware"),
      "Failed to open serial device '%s': %s",
      device_.c_str(),
      e.what());
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(
    rclcpp::get_logger("SingleMotorHardware"),
    "Connected to serial device '%s' at %d baud",
    device_.c_str(),
    baud_rate_);
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SingleMotorHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // Optionally reset state
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SingleMotorHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  comms_.disconnect();
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
SingleMotorHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  state_interfaces.emplace_back(
    joint_name_, hardware_interface::HW_IF_POSITION, &pos_);
  state_interfaces.emplace_back(
    joint_name_, hardware_interface::HW_IF_VELOCITY, &vel_);
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface>
SingleMotorHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  command_interfaces.emplace_back(
    joint_name_, hardware_interface::HW_IF_VELOCITY, &cmd_);
  return command_interfaces;
}

hardware_interface::return_type SingleMotorHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  int32_t ticks = 0;
  comms_.read_encoder_values(ticks, ticks);  // assuming single-channel usage

  // Convert ticks to radians
  const double counts_per_rev = 2688.0;
  double delta_rad = ticks * (2.0 * M_PI / counts_per_rev);

  vel_ = delta_rad / period.seconds();
  pos_ += delta_rad;

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type SingleMotorHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // Send velocity command; second argument unused
  //comms_.set_motor_values(static_cast<float>(cmd_), 0.0f);
  // new (single‐value, newline‐terminated):
  std::ostringstream ss;
  ss << cmd_ << "\n";
  comms_.send_msg(ss.str());

  return hardware_interface::return_type::OK;
}

}  // namespace single_motor_control

PLUGINLIB_EXPORT_CLASS(
  single_motor_control::SingleMotorHardware,
  hardware_interface::SystemInterface)
