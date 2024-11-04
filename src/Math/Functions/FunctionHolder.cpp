#include "FunctionHolder.h"

namespace MathFunctions
{
    FunctionHolder::FunctionHolder(const std::function<double(double)>& f, const std::function<double(double)>& inv)
    : _func(f), _inverse(inv)
    {
    }
}