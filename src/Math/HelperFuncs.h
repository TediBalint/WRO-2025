#ifndef HELPERFUNCS_H
#define HELPERFUNCS_H

#include <cmath>

namespace MathFunctions
{
    inline double log_ab(const double a, const double b)
    {
        return std::log(b) / std::log(a);
    }
}

#endif // HELPERFUNCS_H