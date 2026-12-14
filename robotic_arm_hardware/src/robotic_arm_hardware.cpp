#include "robotic_arm_hardware/pca9685.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace robotic_arm_hardware
{

class RoboticArmHardware : public hardware_interface::SystemInterface
{
public:
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override
  {
    if (hardware_interface::SystemInterface::on_init(info) !=
        hardware_interface::CallbackReturn::SUCCESS)
    {
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (info.joints.size() != 6) {
      RCLCPP_ERROR(
        rclcpp::get_logger("RoboticArmHardware"),
        "Expected 6 joints, but received %zu joints",
        info.joints.size());

      return hardware_interface::CallbackReturn::ERROR;
    }

    joint_names_.clear();

    for (const auto & joint : info.joints) {
      joint_names_.push_back(joint.name);
    }

    /*
     * PCA9685 channel mapping:
     *
     * joint_1 -> CH10 -> Waist
     * joint_2 -> CH11 -> Shoulder
     * joint_3 -> CH12 -> Elbow
     * joint_4 -> CH13 -> Wrist Pitch
     * joint_5 -> CH14 -> Wrist Roll
     * joint_6 -> CH15 -> Gripper
     */
    servo_channels_ = {10, 11, 12, 13, 14, 15};

    /*
     * Physical home positions in degrees.
     */
    home_angles_ = {110.0, 110.0, 10.0, 110.0, 110.0, 110.0};

    /*
     * Physical servo limits in degrees.
     *
     * Wrist roll is restricted to 57–143 degrees.
     */
    servo_min_angles_ = {0.0, 0.0, 0.0, 0.0, 57.0, 0.0};
    servo_max_angles_ = {180.0, 180.0, 180.0, 180.0, 143.0, 180.0};

    /*
     * Direction:
     * +1 means increasing ROS joint position increases servo angle.
     * -1 means increasing ROS joint position decreases servo angle.
     *
     * These can be calibrated later.
     */
    servo_directions_ = {1.0, 1.0, 1.0, 1.0,-1.0, 1.0};

    command_positions_.assign(6, 0.0);
    state_positions_.assign(6, 0.0);
    current_servo_angles_.assign(home_angles_.begin(), home_angles_.end());

    RCLCPP_INFO(
      rclcpp::get_logger("RoboticArmHardware"),
      "Robotic arm hardware initialized");

    return hardware_interface::CallbackReturn::SUCCESS;
  }

  std::vector<hardware_interface::StateInterface> export_state_interfaces()
    override
  {
    std::vector<hardware_interface::StateInterface> state_interfaces;

    for (std::size_t i = 0; i < joint_names_.size(); ++i) {
      state_interfaces.emplace_back(
        joint_names_[i],
        hardware_interface::HW_IF_POSITION,
        &state_positions_[i]);
    }

    return state_interfaces;
  }

  std::vector<hardware_interface::CommandInterface> export_command_interfaces()
    override
  {
    std::vector<hardware_interface::CommandInterface> command_interfaces;

    for (std::size_t i = 0; i < joint_names_.size(); ++i) {
      command_interfaces.emplace_back(
        joint_names_[i],
        hardware_interface::HW_IF_POSITION,
        &command_positions_[i]);
    }

    return command_interfaces;
  }

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    try {
      pca9685_ = std::make_unique<PCA9685>("/dev/i2c-1", 0x40);
      pca9685_->setFrequency(50.0f);

      /*
       * Move every servo to its defined home position.
       */
      for (std::size_t i = 0; i < servo_channels_.size(); ++i) {
        current_servo_angles_[i] = home_angles_[i];
        command_positions_[i] = 0.0;
        state_positions_[i] = 0.0;

        pca9685_->setServoAngle(
          servo_channels_[i],
          static_cast<float>(current_servo_angles_[i]));
      }

      RCLCPP_INFO(
        rclcpp::get_logger("RoboticArmHardware"),
        "PCA9685 activated and servos moved to home positions");

      return hardware_interface::CallbackReturn::SUCCESS;
    } catch (const std::exception & error) {
      RCLCPP_ERROR(
        rclcpp::get_logger("RoboticArmHardware"),
        "Activation failed: %s",
        error.what());

      pca9685_.reset();

      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    pca9685_.reset();

    RCLCPP_INFO(
      rclcpp::get_logger("RoboticArmHardware"),
      "PCA9685 deactivated");

    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::return_type read(
    const rclcpp::Time & /*time*/,
    const rclcpp::Duration & /*period*/) override
  {
    /*
     * PCA9685 is command-only in this project.
     * There is no servo position feedback yet.
     *
     * Therefore, the state is the last commanded position.
     */
    for (std::size_t i = 0; i < 6; ++i) {
      state_positions_[i] =
        servo_directions_[i] *
        ((current_servo_angles_[i] - home_angles_[i]) *
        M_PI / 180.0);
    }

    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type write(
    const rclcpp::Time & /*time*/,
    const rclcpp::Duration & /*period*/) override
  {
    if (!pca9685_) {
      RCLCPP_ERROR(
        rclcpp::get_logger("RoboticArmHardware"),
        "PCA9685 is not active");

      return hardware_interface::return_type::ERROR;
    }

    try {
      /*
       * Move gradually instead of jumping directly to the target.
       * At approximately 100 Hz, 1 degree per cycle is smooth.
       */
      constexpr double max_step_degrees = 7.5;

      for (std::size_t i = 0; i < 6; ++i) {
        const double target_servo_angle =
          home_angles_[i] +
          servo_directions_[i] *
          (command_positions_[i] * 180.0 / M_PI);

        const double limited_target =
          std::clamp(
            target_servo_angle,
            servo_min_angles_[i],
            servo_max_angles_[i]);

        const double difference =
          limited_target - current_servo_angles_[i];

        if (std::abs(difference) <= max_step_degrees) {
          current_servo_angles_[i] = limited_target;
        } else {
          current_servo_angles_[i] +=
            std::copysign(max_step_degrees, difference);
        }

        pca9685_->setServoAngle(
          servo_channels_[i],
          static_cast<float>(current_servo_angles_[i]));
      }

      return hardware_interface::return_type::OK;
    } catch (const std::exception & error) {
      RCLCPP_ERROR(
        rclcpp::get_logger("RoboticArmHardware"),
        "Servo write failed: %s",
        error.what());

      return hardware_interface::return_type::ERROR;
    }
  }

private:
  std::unique_ptr<PCA9685> pca9685_;

  std::vector<std::string> joint_names_;

  std::array<uint8_t, 6> servo_channels_{};

  std::array<double, 6> home_angles_{};
  std::array<double, 6> servo_min_angles_{};
  std::array<double, 6> servo_max_angles_{};
  std::array<double, 6> servo_directions_{};

  std::vector<double> command_positions_;
  std::vector<double> state_positions_;
  std::vector<double> current_servo_angles_;
};

}  // namespace robotic_arm_hardware

PLUGINLIB_EXPORT_CLASS(
  robotic_arm_hardware::RoboticArmHardware,
  hardware_interface::SystemInterface)
