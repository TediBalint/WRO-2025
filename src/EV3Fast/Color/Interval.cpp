#include "Interval.h"
#include <algorithm>

namespace ev3fast
{
    Interval::Interval(const int start, const int end) 
    : _start(std::min(start, end)), _end(std::max(start, end))
    {
    }
    void Interval::set_interval(const int start, const int end)
    {
        _start = start;
        _end = end;
    }
    std::string Interval::ToString() const
    {
        return std::to_string(_start) + " - " + std::to_string(_end);
    }
}