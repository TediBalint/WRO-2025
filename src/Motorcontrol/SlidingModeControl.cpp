#include "SlidingModeControl.h"
#include <cmath>

namespace MotorControl
{
    SlidingModeControl::SlidingModeControl(const double lambda, const double k, const double desired_angle)
    : _LAMBDA(lambda), _K(k), _desired_angle(desired_angle)
    {
        reset();
    }
    double SlidingModeControl::GetCorrection(const double measured_value)
    {
        const double DELTA_TIME = get_delta_time();
        const double ERROR = _desired_angle - measured_value;
        const double DERIVATIVE = (ERROR - _previous_error) /  DELTA_TIME;

        const double S = ERROR + _LAMBDA * DERIVATIVE;

        const double CONTROL_SIGNAL = -_K * (S / std::abs(S));

        _previous_error = ERROR;
        return CONTROL_SIGNAL;
    }
    void SlidingModeControl::reset()
    {
        _previous_error = 0.0;
        get_delta_time();
    }
    double SlidingModeControl::get_delta_time()
    {
        auto now = std::chrono::steady_clock::now();
        _last_time = now;
        return std::chrono::duration_cast<std::chrono::duration<double>>(now - _last_time).count();
    }
}

int main()
{
    return 0;
}