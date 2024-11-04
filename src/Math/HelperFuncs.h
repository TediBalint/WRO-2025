#ifndef HELPERFUNCS_H
#define HELPERFUNCS_H

namespace MathFunctions
{
    inline double log_ab(const double a, const double b)
    {
        return std::log(b) / std::log(a);
    }
}