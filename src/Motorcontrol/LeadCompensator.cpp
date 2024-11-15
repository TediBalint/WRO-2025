#include "LeadCompensator.h"

namespace MotorControl
{
    LeadCompensator::LeadCompensator(const double k, const double z, const double p, const double desired_angle)
    : _K(k), _Z(z), _P(p), _desired_angle(desired_angle)
    {
        reset();
    }
    double LeadCompensator::GetCorrection(const double measured_value)
    {
        const double ERROR = _desired_angle - measured_value;
        const double OUTPUT = _K * ((ERROR + _Z * _previous_error) - _P * _previous_output);

        _previous_error = ERROR;
        _previous_output = OUTPUT;
        return OUTPUT;
    }
    void LeadCompensator::reset()
    {
        _previous_output = 0.0;
        _previous_error = 0.0;
    }
}