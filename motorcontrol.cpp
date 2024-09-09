#include "motorcontrol.h"
#include "ev3fast.h"
#include <cmath>
#include <fstream>

namespace motorcontroll
{


#pragma region PIDController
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
#pragma endregion
#pragma region LeadCompensator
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
#pragma endregion
#pragma region SlidingModeControl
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
#pragma endregion
#pragma region AdaptiveControl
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
#pragma endregion
#pragma region FuzzyControl

    const std::string FuzzyControl::FUZZY_DIR_BASE = "FUZZY_CACHE";

    FuzzyControl::FuzzyControl(const std::string &file_name)
    {
        read_file(ev3fast::Cache::CACHE_DIR_BASE + "/" + FUZZY_DIR_BASE + "/" + file_name);
    }

    FuzzyControl::FuzzyControl(const std::vector<int> &values)
    : _values(values)
    {
    }

    double FuzzyControl::GetCorrection(const int measured_value) const
    {
        if(measured_value >= 0)
        {
            return _values[measured_value];
        }
        return -_values[-measured_value];
    }
    void FuzzyControl::read_file(const std::string &file_path)
    {
        std::ifstream stream(file_path);
        if(!stream.is_open())
        {
            fprintf(stderr, "WARNING: could not find FUZZY_CONTROL_CACHE in: %s\n", (file_path).c_str());
            return;
        }
        std::string text;
        while (getline(stream, text))
        {
            std::vector<std::string> _split = ev3fast::split(text, ';');
            const int value = std::stoi(_split[0]);
            const int index = std::stoi(_split[1]);
            
            if(index >= _values.size())
            {
                _values.resize(index - _values.size() + 1);
            }
            _values[index] = value;
        }
    }
#pragma endregion
}