#pragma once

#include <chrono>
#include <string>
#include <vector>

namespace motorcontroll
{

class PIDController
{
    public:
        PIDController(const double kp, const double ki, const double kd, const double desired_angle);
        double GetCorrection(const double measured_value);

        inline void SetDesiredAngle(const double desired_angle){_desired_angle = desired_angle;}
    private:
        const double _KP;
        const double _KI;
        const double _KD;

        double get_delta_time();
        void reset();

        double _desired_angle;
        double _previous_error;
        double _integral;

        std::chrono::steady_clock::time_point _last_time;
};
class LeadCompensator
{
    public:
        LeadCompensator(const double k, const double z, const double p, const double desired_angle);
        double GetCorrection(const double measured_value);


    private:
        const double _K;
        const double _Z;
        const double _P;
        
        void reset();

        double _desired_angle;
        double _previous_output;
        double _previous_error;
};

class SlidingModeControl
{
    public:
        SlidingModeControl(const double lambda, const double k, const double desired_angle);
        double GetCorrection(const double measured_value);
    private:
        const double _LAMBDA;
        const double _K;

        void reset();

        double get_delta_time();

        double _desired_angle;
        double _previous_error;

        std::chrono::steady_clock::time_point _last_time;


};

class AdaptiveControl
{
    public:
        AdaptiveControl(const double kp, const double lr, const double desired_angle);
        double GetCorrection(const double measured_value);
    private:
        const double _LR;
        double _KP;

        double _desired_angle;
};

class FuzzyControl
{
    public:
        FuzzyControl(const std::string& file_name);
        FuzzyControl(const std::vector<int>& values);
        double GetCorrection(const int measured_value) const;
    private:
        static const std::string FUZZY_DIR_BASE;

        void read_file(const std::string& file_name);
        std::vector<int> _values;
};


}
