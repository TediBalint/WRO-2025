#include "ExponentialFunction.h"
#include "Math/HelperFuncs.h"    
#include <cmath>     
#include <cstdlib>

namespace MathFunctions
{
    ExponentialFunction::ExponentialFunction(const double a)
    : FunctionHolder([a](double x) {return pow(a, x);}, [a](double y) { return log_ab(a, y);})
    {
    }
    ExponentialFunction ExponentialFunction::From2PointsAbs(const int start_speed, const int max_speed, const double distance_cm)
    {
        return ExponentialFunction(pow(std::abs(max_speed) - std::abs(start_speed), 1.0 / std::abs(distance_cm)));
    }
}