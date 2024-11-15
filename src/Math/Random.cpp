#include "Random.h"
#include <cmath>

namespace MathFunctions
{
    Random::Random()
    : _gen(_rd())
    {
    }
    Random &Random::GetInstance()
    {
        static Random instance;
        return instance; 
    }
    int Random::GetInt(const int start, const int end) const
    {
        std::uniform_int_distribution<> dist(std::min(start, end) , std::max(start, end));
        return dist(_gen);
    }
    double Random::GetDouble(const double start, const double end) const
    {
        std::uniform_real_distribution<> dist(std::min(start, end) , std::max(start, end));
        return dist(_gen);
    }
}