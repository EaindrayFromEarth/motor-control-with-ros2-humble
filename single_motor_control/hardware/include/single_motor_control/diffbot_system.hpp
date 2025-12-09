#ifndef SINGLE_MOTOR_CONTROL__DIFFBOT_SYSTEM_HPP_
#define SINGLE_MOTOR_CONTROL__DIFFBOT_SYSTEM_HPP_

#include <string>
#include <vector>
#include <cmath> 
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"

#include "single_motor_control/stm32_comms.hpp"

#ifndef M_PI            
#  define M_PI 3.14159265358979323846
#endif

namespace single_motor_control {

struct Wheel {
  std::string name{};
  int enc{0};
  double cmd{0.0};
  double pos{0.0};
  double vel{0.0};
  double rads_per_count{0.0};
  void setup(const std::string &n, int cpr) {
    name = n; rads_per_count = (2.0*M_PI)/static_cast<double>(cpr);
  }
  double calc_angle() const { return enc * rads_per_count; }
};

class DiffBotHardware : public hardware_interface::SystemInterface {
public:
  using CallbackReturn = hardware_interface::CallbackReturn;
  using return_type    = hardware_interface::return_type;

  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_activate (const rclcpp_lifecycle::State &) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;

  std::vector<hardware_interface::StateInterface>   export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  return_type read (const rclcpp::Time &, const rclcpp::Duration & period) override;
  return_type write(const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  ArduinoComms comms_;
  std::string device_;
  int baud_{115200};
  int timeout_ms_{50};
  int cpr_{2688};

  Wheel left_, right_;
};

} 
#endif
