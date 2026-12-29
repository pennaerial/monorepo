#pragma once

#include <algorithm>

namespace drivers
{
// Gazebo motor model shared by the firmware SITL driver and headless parking test.
inline float wheel_torque(float pwm, double speed_rad_s)
{
  constexpr float MOTOR_TORQUE_CONSTANT = 0.002324f;  // N*m/A
  constexpr float BACK_EMF_CONSTANT = 0.002324f;      // V*s/rad
  constexpr float MOTOR_WINDING_RESISTANCE = 8.955f;  // Ohms
  constexpr float BATTERY_VOLTAGE = 6.0f;             // Volts

  // Additional gearbox constants
  constexpr float GEAR_RATIO = 100.37f;
  constexpr float GEARBOX_EFFICIENCY = 0.66f;  // Estimated

  float motorVelocity = speed_rad_s * GEAR_RATIO;

  float voltage = std::clamp(pwm, -1.0f, 1.0f) * BATTERY_VOLTAGE;

  float current = (voltage - BACK_EMF_CONSTANT * motorVelocity) / MOTOR_WINDING_RESISTANCE;

  float motorTorque = MOTOR_TORQUE_CONSTANT * current;

  float outputTorque = motorTorque * GEAR_RATIO * GEARBOX_EFFICIENCY;

  return outputTorque;
}

}  // namespace drivers
