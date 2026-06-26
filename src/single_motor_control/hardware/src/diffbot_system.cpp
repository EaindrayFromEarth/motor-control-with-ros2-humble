#include "single_motor_control/diffbot_system.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "sensor_msgs/msg/imu.hpp"

#include "pluginlib/class_list_macros.hpp"
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.h>

namespace single_motor_control {

hardware_interface::CallbackReturn DiffBotHardware::on_init(const hardware_interface::HardwareInfo &info) {
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  device_      = info_.hardware_parameters.at("device");
  baud_        = std::stoi(info_.hardware_parameters.at("baud_rate"));
  timeout_ms_  = std::stoi(info_.hardware_parameters.at("timeout_ms"));
  double cpr_default = 1237.0;
  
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

  auto it_mv = info_.hardware_parameters.find("max_wheel_vel");
  if (it_mv != info_.hardware_parameters.end()) {
    max_wheel_vel_ = std::stod(it_mv->second);
  }

  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffBotHardware::on_configure(const rclcpp_lifecycle::State &)
{
  comms_.connect(device_, baud_, timeout_ms_);

  imu_node_ = std::make_shared<rclcpp::Node>("stm32_imu_bridge");
  imu_pub_ = imu_node_->create_publisher<sensor_msgs::msg::Imu>("/imu/data", 10);

  exec_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  exec_->add_node(imu_node_);
  exec_thread_ = std::thread([this]() { exec_->spin(); });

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

hardware_interface::CallbackReturn DiffBotHardware::on_deactivate(const rclcpp_lifecycle::State &)
{
  comms_.write_line("m 0 0\r\n");
  comms_.write_line("z\r\n");

  if (exec_) {
    exec_->cancel();
  }
  if (exec_thread_.joinable()) {
    exec_thread_.join();
  }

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
                      const rclcpp::Duration &)
{
  ArduinoComms::StateSample sample;
  comms_.write_line("e\r\n");

  if (!comms_.read_state_sample(sample)) {
    return hardware_interface::return_type::OK;
  }

  const int lt = sample.left_ticks;
  const int rt = sample.right_ticks;

  imu_gz_ = sample.gyro_z;
  imu_yaw_ = sample.yaw;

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

  // --- Gyro-Z bias compensation (kills slow heading drift at rest) ---
  // When both wheels are still, the true yaw rate is zero, so whatever the gyro
  // reports is bias+noise. Track it with a slow average and subtract it; a small
  // symmetric deadband then pins the at-rest published rate to exactly 0.
  const bool stationary = (std::abs(left_.vel) < 0.10) && (std::abs(right_.vel) < 0.10);
  if (stationary) {
    constexpr double bias_alpha = 0.02;   // ~1 s time constant at the 50 Hz read rate
    gyro_bias_ += bias_alpha * (imu_gz_ - gyro_bias_);
  }
  double gz_corrected = imu_gz_ - gyro_bias_;
  if (std::abs(gz_corrected) < 0.010) gz_corrected = 0.0;
  // -------------------------------------------------------------------

  sensor_msgs::msg::Imu imu_msg;
  imu_msg.header.stamp = time;
  imu_msg.header.frame_id = "base_link";

  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, imu_yaw_);

  imu_msg.orientation.x = q.x();
  imu_msg.orientation.y = q.y();
  imu_msg.orientation.z = q.z();
  imu_msg.orientation.w = q.w();

  imu_msg.angular_velocity.x = 0.0;
  imu_msg.angular_velocity.y = 0.0;
  imu_msg.angular_velocity.z = gz_corrected;

  imu_msg.linear_acceleration.x = 0.0;
  imu_msg.linear_acceleration.y = 0.0;
  imu_msg.linear_acceleration.z = 0.0;

  imu_msg.orientation_covariance = {
    1e6, 0.0, 0.0,
    0.0, 1e6, 0.0,
    0.0, 0.0, 0.2
  };

  imu_msg.angular_velocity_covariance = {
    1e6, 0.0, 0.0,
    0.0, 1e6, 0.0,
    0.0, 0.0, 0.02
  };

  imu_msg.linear_acceleration_covariance = {
    1e6, 0.0, 0.0,
    0.0, 1e6, 0.0,
    0.0, 0.0, 1e6
  };

  imu_pub_->publish(imu_msg);

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type DiffBotHardware::write(const rclcpp::Time &, const rclcpp::Duration & period) {

  const double scale = (max_wheel_vel_ > 1e-9) ? max_wheel_vel_ : 1.0;

  if (std::abs(left_.cmd) < 1e-4 && std::abs(right_.cmd) < 1e-4) {
    left_integral_  = 0.0;   // gyro integral
    right_vel_filt_ = 0.0;   // filtered gz
    comms_.set_motor_values(0.0f, 0.0f);
    return hardware_interface::return_type::OK;
  }

  double dt = period.seconds();
  if (dt <= 0.0 || dt > 0.5) dt = 0.02;

  const double ff_L = std::clamp(left_.cmd / scale, -1.0, 1.0);
  const double ff_R = std::clamp(right_.cmd / scale, -1.0, 1.0);

  const double DB  = 0.80;
  const double mag = std::max(std::abs(ff_L), std::abs(ff_R));
  double cl, cr;
  if (mag < 1e-4) { cl = cr = 0.0; }
  else {
    const double k = (DB + (1.0 - DB) * mag) / mag;
    cl = std::clamp(ff_L * k, -1.0, 1.0);
    cr = std::clamp(ff_R * k, -1.0, 1.0);
  }

  // Direction tracking: reset gyro integral on direction change to avoid carryover.
  // Skip gyro PI entirely during rotations (wheels in opposite directions).
  static bool last_forward = true;
  const bool is_forward  = (ff_L >= 0.0);
  const bool is_rotation = (ff_L > 1e-4 && ff_R < -1e-4) || (ff_L < -1e-4 && ff_R > 1e-4);
  if (is_forward != last_forward) {
    left_integral_  = 0.0;
    right_vel_filt_ = 0.0;
    last_forward = is_forward;
  }
  if (is_rotation) {
    left_integral_  = 0.0;
    right_vel_filt_ = 0.0;
  }

  if (is_forward && !is_rotation) {
    // FORWARD: gyro PI correction.
    // ω = (v_R - v_L) / L → ω > 0 = CCW (left turn) = imu_gz_ > 0.
    // gz > 0 (turning left): speed up left (+cl), slow right (-cr).
    // right_vel_filt_ = filtered gyro state (alpha=0.08 → τ≈0.25s at 50Hz).
    // left_integral_ = gyro error integral.
    // constexpr double alpha_g = 0.15;
    // right_vel_filt_ = alpha_g * imu_gz_ + (1.0 - alpha_g) * right_vel_filt_;

    // target_gz: expected yaw rate from commanded wheel velocity difference.
    // ω = (v_R - v_L) / L = (right.cmd - left.cmd) * R / L
    // constexpr double L_OVER_RL = 0.4547 / 0.0325;  // calibrated wheel_separation / radius
    // const double target_gz = (right_.cmd - left_.cmd) / L_OVER_RL;
    // const double gz_err    = right_vel_filt_ - target_gz;

    // constexpr double Kp_g  = 1.0;
    // constexpr double Ki_g  = 0.5;
    // constexpr double I_LIM = 0.40;
    // left_integral_ = std::clamp(left_integral_ + gz_err * dt, -I_LIM, I_LIM);

    // const double gz_corr = std::clamp(Kp_g * gz_err + Ki_g * left_integral_, -0.40, 0.40);
    // cl = std::clamp(cl + gz_corr, -1.0, 1.0);
    // cr = std::clamp(cr - gz_corr, -1.0, 1.0);

    static int counter_f = 0;
    if (++counter_f % 25 == 0) {
      RCLCPP_INFO(
        rclcpp::get_logger("DiffBotHardware"),
        "FWD pass-through cl=%.3f cr=%.3f gz=%.3f",
        cl, cr, imu_gz_);
    }
  } else if (!is_rotation) {
    // BACKWARD (straight): gyro has bias offset during reverse — use static LEFT_SCALE instead.
    // LEFT motor is naturally faster backward too; reduce it by 4% to balance.
    constexpr double LEFT_SCALE_BWD = 1.0;
    cl *= LEFT_SCALE_BWD;

    static int counter_b = 0;
    if (++counter_b % 25 == 0) {
      RCLCPP_INFO(rclcpp::get_logger("DiffBotHardware"),
        "BWD  cl=%.3f cr=%.3f", cl, cr);
    }
  }
  // else: rotation — use comp() outputs directly, no correction

  comms_.set_motor_values(static_cast<float>(cl), static_cast<float>(cr));
  return hardware_interface::return_type::OK;
}

} 

PLUGINLIB_EXPORT_CLASS(single_motor_control::DiffBotHardware,
                       hardware_interface::SystemInterface)
