#include "LinearFunction.h"

namespace MathFunctions
{
    LinearFunction::LinearFunction()
    : FunctionHolder([](double x) { return x;}, [](double x) {return x;})
    {
    }

    LinearFunction::LinearFunction(const double m, const double b) 
    : FunctionHolder([m,b](double x) { return m * x + b;}, [m,b](double y) { return (y - b)/ m;})
    {
    }
    LinearFunction LinearFunction::From2PointsAbs(const double x1, const double x2, const double y1, const double y2)
    {
        const double m = (std::abs(y2) - std::abs(y1)) / (std::abs(x2) - std::abs(x1));
        const double b = std::abs(y1) - std::abs(x1) * m;
        return LinearFunction(m, b);
    }
    LinearFunction LinearFunction::From2PointsMaxSlope(const double x1, const double x2, const double y1, const double y2, const double max_slope)
    {
        const double m = (std::abs(y2) - std::abs(y1)) / (std::abs(x2) - std::abs(x1));
        const double b = std::abs(y1) - std::abs(x1) * m;
        return LinearFunction(std::min(m, max_slope), b);
    }
}