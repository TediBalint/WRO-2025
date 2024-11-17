#ifndef LINEARFUNCTION_H
#define LINEARFUNCTION_H

#include "FunctionHolder.h"
#include <cmath>
#include <algorithm>

namespace MathFunctions
{
    class LinearFunction : public FunctionHolder
    {
        public:
            LinearFunction();
            LinearFunction(const double m, const double b);
            static LinearFunction From2PointsAbs(const double x1, const double x2, const double y1, const double y2);
            static LinearFunction From2PointsMaxSlope(const double x1, const double x2, const double y1, const double y2, const double max_slope);
    };
}

#endif // LINEARFUNCTION_H
