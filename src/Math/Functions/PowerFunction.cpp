#include "PowerFunction.h"
#include <cmath>
#include "Math/HelperFuncs.h"
#include <cstdlib>

namespace MathFunctions
{
    PowerFunction::PowerFunction(const double a)
    : FunctionHolder([a](double x) {return pow(x, a);}, [a](double y) { return pow(y, 1 / a);})
    {
    }
    PowerFunction PowerFunction::From2PointsAbs(const int start_speed, const int max_speed, const double distance_cm)
    {
        return PowerFunction(log_ab(std::abs(distance_cm), std::abs(max_speed) - std::abs(start_speed)));
    }
}