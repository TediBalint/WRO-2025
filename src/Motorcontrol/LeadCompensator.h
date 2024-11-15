#ifndef LEADCOMPENSATOR_H
#define LEADCOMPENSATOR_H

namespace MotorControl
{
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
}

#endif // LEADCOMPENSATOR_H