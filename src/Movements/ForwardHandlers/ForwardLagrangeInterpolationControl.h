#ifndef FORWARDLAGRANGEINTERPOLATIONCONTROL_H
#define FORWARDLAGRANGEINTERPOLATIONCONTROL_H

#include "ForwardProportionalControl.h"
#include "Robot/Robot.h"

#include "Math/Functions/LinearFunction.h"
#include "Math/Functions/PolynomialFunction.h"

namespace robot
{
    class ForwardLagrangeInterpolationControl : public ForwardProportionalControl
    {
        public:
            explicit ForwardLagrangeInterpolationControl(Robot &robot);
        private:
            MathFunctions::PolynomialFunction acceleration_motor_position_function_;
            MathFunctions::LinearFunction acceleration_gyro_angle_proportional_function_;
            MathFunctions::LinearFunction acceleration_gyro_rate_proportional_function_;
            MathFunctions::PolynomialFunction deceleration_motor_position_function_;
            MathFunctions::LinearFunction deceleration_gyro_angle_proportional_function_;
            MathFunctions::LinearFunction deceleration_gyro_rate_proportional_function_;
    };
}

#endif // FORWARDLAGRANGEINTERPOLATIONCONTROL_H