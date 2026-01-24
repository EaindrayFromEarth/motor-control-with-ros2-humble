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
  double cpr_default = 2464.0;  // fallback
  
  auto it_def = info_.hardware_parameters.find("enc_counts_per_rev");
  if (it_def != info_.hardware_parameters.end()) {
    cpr_default = std::stod(it_def->second);
  }
  
  auto itL = info_.hardware_parameters.find("left_enc_counts_per_rev");
  auto itR = info_.hardware_parameters.find("right_enc_counts_per_rev");
  
  left_cpr_  = (itL != info_.hardware_parameters.end()) ? std::stod(itL->second) : cpr_default;
  right_cpr_ = (itR != info_.hardware_parameters.end()) ? std::stod(itR->second) : cpr_default;
  
  left_.setup (info_.hardware_parameters.at("left_wheel_name"),  left_cpr_);
  right_.setup(info_.hardware_parameters.at("right_wheel_name"), right_cpr_);
   
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffBotHardware::on_configure(const rclcpp_lifecycle::State &) {
  comms_.connect(device_, baud_, timeout_ms_);
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffBotHardware::on_activate(const rclcpp_lifecycle::State&)
{
  comms_.write_line("m 0 0\r\n");
  comms_.write_line("z\r\n");

  // reset timing state so first read doesn't spike
  have_last_ok_ = false;
  last_ok_time_ = rclcpp::Time(0,0,RCL_ROS_TIME);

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
DiffBotHardware::read(const rclcpp::Time & time,
                      const rclcpp::Duration & /*period*/)
{
  comms_.write_line("e\r\n");

  int lt = 0, rt = 0;
  if (!comms_.read_dual_encoders(lt, rt)) {
    // no new sample -> keep state, DO NOT compute new velocity
    return hardware_interface::return_type::OK;
  }

  // Convert ticks -> radians
  const double lcpr = (left_cpr_  > 1e-9) ? left_cpr_  : 1.0;
  const double rcpr = (right_cpr_ > 1e-9) ? right_cpr_ : 1.0;
  
  const double new_left_pos  = static_cast<double>(lt) * (2.0 * M_PI / lcpr);
  const double new_right_pos = static_cast<double>(rt) * (2.0 * M_PI / rcpr);
  
  if (!have_last_ok_) {
    have_last_ok_  = true;
    last_ok_time_  = time;
    left_.pos      = new_left_pos;
    right_.pos     = new_right_pos;
    left_.vel      = 0.0;
    right_.vel     = 0.0;
    return hardware_interface::return_type::OK;
  }

  const double dt = (time - last_ok_time_).seconds();
  if (dt <= 0.0) {
    return hardware_interface::return_type::OK;
  }

  left_.vel  = (new_left_pos  - left_.pos)  / dt;
  right_.vel = (new_right_pos - right_.pos) / dt;

  left_.pos  = new_left_pos;
  right_.pos = new_right_pos;

  last_ok_time_ = time;

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type DiffBotHardware::write(const rclcpp::Time &, const rclcpp::Duration &) {

  static int counter = 0;
  if (++counter % 25 == 0) {   // 50 Hz / 25 = 2 Hz
    RCLCPP_INFO(
      rclcpp::get_logger("DiffBotHardware"),
      "CMD left=%.3f right=%.3f",
      left_.cmd, right_.cmd
    );
  }

  comms_.set_motor_values(
    static_cast<float>(left_.cmd),
    static_cast<float>(right_.cmd)
  );

  return hardware_interface::return_type::OK;
}

} 

PLUGINLIB_EXPORT_CLASS(single_motor_control::DiffBotHardware,
                       hardware_interface::SystemInterface)
