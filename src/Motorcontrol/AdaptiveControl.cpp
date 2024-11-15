#include "AdaptiveControl.h"

namespace MotorControl
{
    AdaptiveControl::AdaptiveControl(const double kp, const double lr, const double desired_angle)
    : _KP(kp), _LR(lr), _desired_angle(desired_angle)
    {
    }
    double AdaptiveControl::GetCorrection(const double measured_value)
    {
        const double error = _desired_angle - measured_value;
        _KP += _LR * error;
        return _KP * error;
    }
}
