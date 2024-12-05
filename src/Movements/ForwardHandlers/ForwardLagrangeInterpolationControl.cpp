#include "ForwardLagrangeInterpolationControl.h"
#include "Math/Functions/FunctionHolder.h"

namespace robot
{
    ForwardLagrangeInterpolationControl::ForwardLagrangeInterpolationControl(Robot &robot)
    : acceleration_motor_position_function_(
        MathFunctions::PolynomialFunction::LagrangeInterpolation({
              {0, 60.0}, {10, 80.0}, {20, 110.0}, {30, 140.0},
              {40, 200.0}, {50, 270.0}, {60, 360.0}, {70, 420.0}, {80, 500.0}, {90, 550.0}, {100, 600.0}, {110, 650.0}, {120, 740.0}, {130, 820.0}, {140, 880.0}, {150, 940.0}, {160, 1000.0}, {500, 1000.0}})),
        acceleration_gyro_angle_proportional_function_(MathFunctions::LinearFunction(0.0, 0.00)),
        acceleration_gyro_rate_proportional_function_(MathFunctions::LinearFunction(0.0, 0.000)),
        deceleration_motor_position_function_(
        MathFunctions::PolynomialFunction::LagrangeInterpolation({
                {320, 1000.0}, {260, 800.0}, {200, 650.0}, {150, 450.0},
                {100, 250.0}, {50, 140.0}, {30, 100.0}, {0, 60.0}})),
        deceleration_gyro_angle_proportional_function_(MathFunctions::LinearFunction(0.000, 0.0)),
        deceleration_gyro_rate_proportional_function_(MathFunctions::LinearFunction(0.0, 0.0)),
        ForwardProportionalControl
        (
            robot,
            acceleration_motor_position_function_,
            acceleration_gyro_angle_proportional_function_,
            acceleration_gyro_rate_proportional_function_,
            20.0,                     // middle_gyro_proportional_gain
            0.7,                      // middle_motor_proportional_gain
            deceleration_motor_position_function_,
            deceleration_gyro_angle_proportional_function_,
            deceleration_gyro_rate_proportional_function_
        )
    {
    }
}