#include "Interval.h"
#include <algorithm>

namespace ev3fast
{
    Interval::Interval(const int start, const int end) 
    : _start(std::min(start, end)), _end(std::max(start, end))
    {
    }
}