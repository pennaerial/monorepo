// Narrow C interface for Python. Compile against the same wheel loop as the firmware.
#include "wheel_drive.hpp"
#include "wheel_torque.hpp"

extern "C" void step_drive(
    int64_t now_us,
    double left,
    double right,
    double sequence,
    double measured_left,
    double measured_right,
    double shaft_left,
    double shaft_right,
    double* output
)
{
  static WheelDrive drive;
  drive.receive(left, right, sequence, now_us);
  auto pwm = drive.update(now_us, measured_left, measured_right);
  output[0] = pwm.left;
  output[1] = pwm.right;
  output[2] = drivers::wheel_torque(pwm.left, shaft_left);
  output[3] = drivers::wheel_torque(pwm.right, shaft_right);
}
