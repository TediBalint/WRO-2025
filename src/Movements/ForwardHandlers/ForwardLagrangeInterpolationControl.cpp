#include "ForwardLagrangeInterpolationControl.h"
#include "Math/Functions/PolynomialFunction.h"

namespace robot
{
    ForwardLagrangeInterpolationControl::ForwardLagrangeInterpolationControl(Robot &robot)
    : ForwardProportionalControl
    (
        robot,
        MathFunctions::PolynomialFunction::LagrangeInterpolation
        (
            {{0, 60.0},
            {10, 80.0},
            {20, 115.0},
            {30, 160.0},
            {40, 230.0},
            {100, 650.0},
            {160, 1000-0}}
        ),
        MathFunctions::LinearFunction(0.0, 0.01),
        MathFunctions::LinearFunction(0.0, 0.003),
        20.0,
        0.7,
        MathFunctions::PolynomialFunction::LagrangeInterpolation
        (
            {{320, 1000.0},
             {260, 600.0},
             {200, 350.0},
             {150, 250.0},
             {100, 160.0},
             {50, 100.0},
             {30, 80.0},
             {0, 60.0}
            }
        ),
        MathFunctions::LinearFunction(0.005, 0.5),
        MathFunctions::LinearFunction(0.0, 0.0)
    )
    {
    }
}