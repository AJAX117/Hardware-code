#ifndef ROBOTIC_ARM_HARDWARE__PCA9685_HPP_
#define ROBOTIC_ARM_HARDWARE__PCA9685_HPP_

#include <cstdint>
#include <string>

namespace robotic_arm_hardware
{

class PCA9685
{
public:
  PCA9685(const std::string & device, uint8_t address);
  ~PCA9685();

  PCA9685(const PCA9685 &) = delete;
  PCA9685 & operator=(const PCA9685 &) = delete;

  void setFrequency(float frequency);
  void setPWM(uint8_t channel, uint16_t on, uint16_t off);
  void setServoPulse(uint8_t channel, float pulse_us);
  void setServoAngle(uint8_t channel, float angle);

private:
  int fd_;

  static constexpr uint8_t MODE1 = 0x00;
  static constexpr uint8_t MODE2 = 0x01;
  static constexpr uint8_t PRESCALE = 0xFE;
  static constexpr uint8_t LED0_ON_L = 0x06;

  void writeRegister(uint8_t reg, uint8_t value);
  uint8_t readRegister(uint8_t reg);
};

}  // namespace robotic_arm_hardware

#endif  // ROBOTIC_ARM_HARDWARE__PCA9685_HPP_
