#ifndef FORWARDLINEARSPLINECONTROL_H
#define FORWARDLINEARSPLINECONTROL_H

#include "ForwardProportionalControl.h"
#include "Robot/Robot.h"
#include "Math/Functions/LinearSpline.h"

namespace robot
{
    class ForwardLinearSplineControl : public ForwardProportionalControl
    {
        public:
            explicit ForwardLinearSplineControl(Robot &robot);
        private:
            MathFunctions::LinearSpline acceleration_motor_position_function_;
            MathFunctions::LinearFunction acceleration_gyro_angle_proportional_function_;
            MathFunctions::LinearFunction acceleration_gyro_rate_proportional_function_;
            MathFunctions::LinearSpline deceleration_motor_position_function_;
            MathFunctions::LinearFunction deceleration_gyro_angle_proportional_function_;
            MathFunctions::LinearFunction deceleration_gyro_rate_proportional_function_;

            constexpr static double _MIDDLE_GYRO_PROPORTIONAL_GAIN = 20.0; 
            constexpr static double _MIDDLE_MOTOR_PROPORTIONAL_GAIN = 0.7;
    };
}

#endif // FORWARDLINEARSPLINECONTROL_H