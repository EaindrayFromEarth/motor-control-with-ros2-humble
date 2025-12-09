#include "single_motor_control/diffbot_system.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"

#include "pluginlib/class_list_macros.hpp"
#include <rclcpp/rclcpp.hpp>

namespace single_motor_control {

hardware_interface::CallbackReturn DiffBotHardware::on_init(const hardware_interface::HardwareInfo &info) {
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  device_      = info_.hardware_parameters.at("device");
  baud_        = std::stoi(info_.hardware_parameters.at("baud_rate"));
  timeout_ms_  = std::stoi(info_.hardware_parameters.at("timeout_ms"));
  cpr_         = std::stoi(info_.hardware_parameters.at("enc_counts_per_rev"));
  left_.setup (info_.hardware_parameters.at("left_wheel_name"),  cpr_);
  right_.setup(info_.hardware_parameters.at("right_wheel_name"), cpr_);
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffBotHardware::on_configure(const rclcpp_lifecycle::State &) {
  comms_.connect(device_, baud_, timeout_ms_);
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffBotHardware::on_activate(const rclcpp_lifecycle::State&) {
  comms_.write_line("E\r\n");   
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffBotHardware::on_deactivate(const rclcpp_lifecycle::State &) {
  comms_.disconnect();
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
single_motor_control::DiffBotHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> s;
  s.emplace_back(left_.name,  hardware_interface::HW_IF_POSITION, &left_.pos);
  s.emplace_back(left_.name,  hardware_interface::HW_IF_VELOCITY, &left_.vel);
  s.emplace_back(right_.name, hardware_interface::HW_IF_POSITION, &right_.pos);
  s.emplace_back(right_.name, hardware_interface::HW_IF_VELOCITY, &right_.vel);
  return s;
}

std::vector<hardware_interface::CommandInterface>
single_motor_control::DiffBotHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> c;
  c.emplace_back(left_.name,  hardware_interface::HW_IF_VELOCITY, &left_.cmd);
  c.emplace_back(right_.name, hardware_interface::HW_IF_VELOCITY, &right_.cmd);
  return c;
}


hardware_interface::return_type
single_motor_control::DiffBotHardware::read(
    const rclcpp::Time & time, const rclcpp::Duration & period)
{
  comms_.write_line("E\n");  
  int lt = 0, rt = 0;
  if (!comms_.read_dual_encoders(lt, rt)) {
    return hardware_interface::return_type::OK;  // keep last pos/vel
  }

  const double dt = period.seconds();
  const double prev_lp = left_.pos, prev_rp = right_.pos;

  left_.enc  = lt;  right_.enc = rt;          // absolute counts, as agreed with firmware
  left_.pos  = left_.calc_angle();            // ticks -> radians
  right_.pos = right_.calc_angle();
  left_.vel  = (left_.pos  - prev_lp) / dt;
  right_.vel = (right_.pos - prev_rp) / dt;

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type DiffBotHardware::write(const rclcpp::Time &, const rclcpp::Duration &) {
  // Send "<left_vel> <right_vel>\r\n" in rad/s 
  comms_.set_motor_values(static_cast<float>(left_.cmd), static_cast<float>(right_.cmd));
  return hardware_interface::return_type::OK;
}

} 

PLUGINLIB_EXPORT_CLASS(single_motor_control::DiffBotHardware,
                       hardware_interface::SystemInterface)
