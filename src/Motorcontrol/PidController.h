#ifndef PIDCONTROLLER_H
#define PIDCONTROLLER_H

#include <chrono>

namespace MotorControl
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
}

#endif // PIDCONTROLLER_H