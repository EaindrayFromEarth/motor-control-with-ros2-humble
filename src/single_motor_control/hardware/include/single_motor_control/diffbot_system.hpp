#ifndef SINGLE_MOTOR_CONTROL__DIFFBOT_SYSTEM_HPP_
#define SINGLE_MOTOR_CONTROL__DIFFBOT_SYSTEM_HPP_

#include <string>
#include <thread>
#include <vector>
#include <cmath> 
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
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

  void setup(const std::string &n, double cpr) {
    name = n;
    if (cpr <= 1e-9) cpr = 1.0;                 // avoid divide-by-zero
    rads_per_count = (2.0 * M_PI) / cpr;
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
  double cpr_{2688.0};
  double left_cpr_{0.0};
  double right_cpr_{0.0};
  double max_wheel_vel_{12.3};
  rclcpp::Time last_ok_time_{0, 0, RCL_ROS_TIME};
  bool have_last_ok_{false};

  rclcpp::Node::SharedPtr imu_node_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> exec_;
  std::thread exec_thread_;

  double imu_gz_{0.0};
  double imu_yaw_{0.0};
  double gyro_bias_ = 0.0;   // running estimate of gyro-z bias (rad/s), removed in read()

  Wheel left_, right_;

  // Per-wheel velocity PI state
  double left_integral_{0.0};
  double right_integral_{0.0};
  double left_vel_filt_{0.0};
  double right_vel_filt_{0.0};
};

} 
#endif
