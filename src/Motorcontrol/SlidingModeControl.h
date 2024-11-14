#ifndef SLDINGMODECONTROL_H
#define SLDINGMODECONTROL_H

#include <chrono>

namespace MotorControl
{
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
}

#endif // SLDINGMODECONTROL_H