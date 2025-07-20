#ifndef SINGLE_MOTOR_CONTROL__SINGLE_MOTOR_SYSTEM_HPP_
#define SINGLE_MOTOR_CONTROL__SINGLE_MOTOR_SYSTEM_HPP_

#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"  // for HW_IF_POSITION, HW_IF_VELOCITY
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"

// Serial comms wrapper in this package
#include "single_motor_control/stm32_comms.hpp"

namespace single_motor_control
{

class SingleMotorHardware : public hardware_interface::SystemInterface
{
public:
  using CallbackReturn = hardware_interface::CallbackReturn;
  using return_type   = hardware_interface::return_type;

  // Lifecycle callbacks
  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  //CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;

  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  // Export interfaces
  std::vector<hardware_interface::StateInterface>   export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  // Read/write cycle
  return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  ArduinoComms comms_;
  std::string device_;
  int         baud_rate_;
  std::string joint_name_;

  // Joint state & command
  double pos_ = 0.0;
  double vel_ = 0.0;
  double cmd_ = 0.0;
};

}  // namespace single_motor_control

#endif  // SINGLE_MOTOR_CONTROL__SINGLE_MOTOR_SYSTEM_HPP_
