#ifndef POWERFUNCTION_H
#define POWERFUNCTION_H

#include "FunctionHolder.h"


namespace MathFunctions
{
    class PowerFunction : public FunctionHolder
    {
        public:
            PowerFunction(const double a);
            static PowerFunction From2PointsAbs(const int start_speed, const int max_speed, const double distance_cm);
    };
}

#endif // POWERFUNCTION_H