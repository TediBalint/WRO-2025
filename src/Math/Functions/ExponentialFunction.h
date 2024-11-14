#ifndef EXPONENTIALFUNCTION_H
#define EXPONENTIALFUNCTION_H
#include "FunctionHolder.h"

namespace MathFunctions
{
    class ExponentialFunction : public FunctionHolder
    {
        public:
            ExponentialFunction(const double a);
            static ExponentialFunction From2PointsAbs(const int start_speed, const int max_speed, const double distance_cm);
    };
}

#endif // EXPONENTIALFUNCTION_H
