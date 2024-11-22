#include "ForwardLagrangeInterpolationControl.h"
#include "Math/Functions/FunctionHolder.h"
#include "Math/Functions/PolynomialFunction.h"
#include "Math/Functions/LinearFunction.h"

namespace robot
{
    ForwardLagrangeInterpolationControl::ForwardLagrangeInterpolationControl(Robot &robot)
    : acceleration_motor_position_function_(
        MathFunctions::PolynomialFunction::LagrangeInterpolation({
              {0, 60.0}, {10, 80.0}, {20, 130.0}, {30, 190.0},
              {40, 310.0}, {110, 650.0}, {160, 1000.0}})),
        acceleration_gyro_angle_proportional_function_(MathFunctions::LinearFunction(0.0, 0.01)),
        acceleration_gyro_rate_proportional_function_(MathFunctions::LinearFunction(0.0, 0.003)),
        deceleration_motor_position_function_(
        MathFunctions::PolynomialFunction::LagrangeInterpolation({
                {320, 1000.0}, {260, 800.0}, {200, 650.0}, {150, 450.0},
                {100, 250.0}, {50, 140.0}, {30, 100.0}, {0, 60.0}})),
        deceleration_gyro_angle_proportional_function_(MathFunctions::LinearFunction(0.005, 0.5)),
        deceleration_gyro_rate_proportional_function_(MathFunctions::LinearFunction(0.0, 0.0)),
        ForwardProportionalControl(
          robot,
          acceleration_motor_position_function_.Get(),
          acceleration_gyro_angle_proportional_function_.Get(),
          acceleration_gyro_rate_proportional_function_.Get(),
          20.0,                     // middle_gyro_proportional_gain
          0.7,                      // middle_motor_proportional_gain
          deceleration_motor_position_function_.Get(),
          deceleration_gyro_angle_proportional_function_.Get(),
          deceleration_gyro_rate_proportional_function_.Get())
    {
    }
}