#include "robotic_arm_hardware/pca9685.hpp"

#include <cmath>
#include <fcntl.h>
#include <stdexcept>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/i2c-dev.h>

namespace robotic_arm_hardware
{

PCA9685::PCA9685(const std::string & device, uint8_t address)
: fd_(-1)
{
  fd_ = open(device.c_str(), O_RDWR);

  if (fd_ < 0) {
    throw std::runtime_error("Cannot open I2C device: " + device);
  }

  if (ioctl(fd_, I2C_SLAVE, address) < 0) {
    close(fd_);
    fd_ = -1;
    throw std::runtime_error("Cannot connect to PCA9685");
  }

  writeRegister(MODE2, 0x04);
  writeRegister(MODE1, 0x20);

  usleep(5000);
}

PCA9685::~PCA9685()
{
  if (fd_ >= 0) {
    close(fd_);
  }
}

void PCA9685::writeRegister(uint8_t reg, uint8_t value)
{
  uint8_t data[2] = {reg, value};

  if (write(fd_, data, 2) != 2) {
    throw std::runtime_error("I2C register write failed");
  }
}

uint8_t PCA9685::readRegister(uint8_t reg)
{
  if (write(fd_, &reg, 1) != 1) {
    throw std::runtime_error("I2C register select failed");
  }

  uint8_t value = 0;

  if (read(fd_, &value, 1) != 1) {
    throw std::runtime_error("I2C register read failed");
  }

  return value;
}

void PCA9685::setFrequency(float frequency)
{
  uint8_t prescale = static_cast<uint8_t>(
    std::round(25000000.0 / (4096.0 * frequency) - 1.0));

  uint8_t old_mode = readRegister(MODE1);

  writeRegister(MODE1, (old_mode & 0x7F) | 0x10);
  writeRegister(PRESCALE, prescale);
  writeRegister(MODE1, old_mode & 0xEF);

  usleep(5000);

  writeRegister(MODE1, (old_mode & 0xEF) | 0x80);
}

void PCA9685::setPWM(uint8_t channel, uint16_t on, uint16_t off)
{
  if (channel > 15) {
    throw std::runtime_error("Invalid PCA9685 channel");
  }

  uint8_t reg = LED0_ON_L + (4 * channel);

  uint8_t data[5] = {
    reg,
    static_cast<uint8_t>(on & 0xFF),
    static_cast<uint8_t>((on >> 8) & 0x0F),
    static_cast<uint8_t>(off & 0xFF),
    static_cast<uint8_t>((off >> 8) & 0x0F)
  };

  if (write(fd_, data, 5) != 5) {
    throw std::runtime_error("PCA9685 PWM write failed");
  }
}

void PCA9685::setServoPulse(uint8_t channel, float pulse_us)
{
  uint16_t counts = static_cast<uint16_t>(
    std::round(pulse_us * 4096.0 / 20000.0));

  setPWM(channel, 0, counts);
}

void PCA9685::setServoAngle(uint8_t channel, float angle)
{
  float pulse_us = 500.0f + (angle / 180.0f) * 2000.0f;

  setServoPulse(channel, pulse_us);
}

}  // namespace robotic_arm_hardware
