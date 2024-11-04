#include "PidController.h"

namespace motorcontrol
{
    PIDController::PIDController(const double kp, const double ki, const double kd, const double desired_angle)
    : _KP(kp), _KI(ki), _KD(kd), _desired_angle(desired_angle)
    {
        reset();
    }
    double PIDController::get_delta_time()
    {
        auto now = std::chrono::steady_clock::now();
        const double DT = std::chrono::duration_cast<std::chrono::duration<double>>(now - _last_time).count();
        _last_time = now;
        return DT;
    }
    void PIDController::reset()
    {
        _previous_error = 0.0;
        _integral = 0.0;
        _last_time = std::chrono::steady_clock::now();
    }
    double PIDController::GetCorrection(const double measured_value)
    {
        const double DELTA_TIME = get_delta_time();
        
        const double ERROR = _desired_angle - measured_value;

        const double P = _KP * ERROR;
        
        _integral += ERROR * DELTA_TIME;
        const double I = _KI * _integral;

        const double DERIVATIVE = (ERROR - _previous_error) / DELTA_TIME;
        const double D = _KD * DERIVATIVE;

        _previous_error = ERROR;
        return P + I + D;
    }
}