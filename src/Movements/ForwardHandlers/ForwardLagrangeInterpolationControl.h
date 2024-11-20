#ifndef FORWARDLAGRANGEINTERPOLATIONCONTROL_H
#define FORWARDLAGRANGEINTERPOLATIONCONTROL_H

#include "ForwardProportionalControl.h"
#include "Robot/Robot.h"
#include "Math/Functions/PolynomialFunction.h"
#include "Math/Functions/LinearFunction.h"

namespace robot
{
    class ForwardLagrangeInterpolationControl : public ForwardProportionalControl
    {
        public:
            ForwardLagrangeInterpolationControl(Robot& robot);

        private:
            const MathFunctions::PolynomialFunction lagrange1;
            const MathFunctions::LinearFunction gyro_angle_kp;
            const MathFunctions::LinearFunction gyro_rate_kp;
            const MathFunctions::PolynomialFunction lagrange2;
            const MathFunctions::LinearFunction correction_rate;
            const MathFunctions::LinearFunction zero_function;
    };
}

#endif // FORWARDLAGRANGEINTERPOLATIONCONTROL_H