#ifndef FORWARDLAGRANGEINTERPOLATIONCONTROL_H
#define FORWARDLAGRANGEINTERPOLATIONCONTROL_H

#include "ForwardProportionalControl.h"
#include "Robot/Robot.h"

#include "Math/Functions/FunctionHolderWrapper.h"

namespace robot
{
    class ForwardLagrangeInterpolationControl : public ForwardProportionalControl
    {
        public:
            explicit ForwardLagrangeInterpolationControl(Robot &robot);
        private:
            MathFunctions::FunctionHolderWrapper acceleration_motor_position_function_;
            MathFunctions::FunctionHolderWrapper acceleration_gyro_angle_proportional_function_;
            MathFunctions::FunctionHolderWrapper acceleration_gyro_rate_proportional_function_;
            MathFunctions::FunctionHolderWrapper deceleration_motor_position_function_;
            MathFunctions::FunctionHolderWrapper deceleration_gyro_angle_proportional_function_;
            MathFunctions::FunctionHolderWrapper deceleration_gyro_rate_proportional_function_;
    };
}

#endif // FORWARDLAGRANGEINTERPOLATIONCONTROL_H