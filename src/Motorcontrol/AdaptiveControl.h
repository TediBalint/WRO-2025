#ifndef ADAPTIVECONTROL_H
#define ADAPTIVECONTROL_H

namespace MotorControl
{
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
}

#endif // ADAPTIVECONTROL_H