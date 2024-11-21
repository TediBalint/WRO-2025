#include "ForwardLagrangeInterpolationControl.h"
#include "Math/Functions/FunctionHolder.h"

namespace robot
{
    ForwardLagrangeInterpolationControl::ForwardLagrangeInterpolationControl(Robot &robot)
    : lagrange1(MathFunctions::PolynomialFunction::LagrangeInterpolation(
          {{0, 60.0}, 
          {10, 80.0}, 
          {20, 130.0}, 
          {30, 190.0}, 
          {40, 310.0}, 
          {110, 650.0}, 
          {160, 1000.0}})),
      gyro_angle_kp(0.0, 0.01),
      gyro_rate_kp(0.0, 0.003),
      lagrange2(MathFunctions::PolynomialFunction::LagrangeInterpolation(
          {{320, 1000.0}, 
          {260, 800.0}, 
          {200, 650.0}, 
          {150, 450.0}, 
          {100, 250.0}, 
          {50, 140.0}, 
          {30, 100.0}, 
          {0, 60.0}})),
      correction_rate(0.005, 0.5),
      zero_function(0.0, 0.0),
      ForwardProportionalControl(
          robot,
          static_cast<const MathFunctions::FunctionHolder&>(lagrange1),
          static_cast<const MathFunctions::FunctionHolder&>(gyro_angle_kp),
          static_cast<const MathFunctions::FunctionHolder&>(gyro_rate_kp),
          20.0,
          0.7,
          static_cast<const MathFunctions::FunctionHolder&>(lagrange2),
          static_cast<const MathFunctions::FunctionHolder&>(correction_rate),
          static_cast<const MathFunctions::FunctionHolder&>(zero_function))
    {
    }
}