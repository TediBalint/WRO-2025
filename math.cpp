#include "math.h"
#include <numeric>

namespace math
{

#pragma region Function Class Implementations
    #pragma region FunctionHolder
    FunctionHolder::FunctionHolder(const std::function<double(double)>& f, const std::function<double(double)>& inv)
    : _func(f), _inverse(inv)
    {
    }
    #pragma endregion
    #pragma region CachedFunctionHolder
    CachedFunction::CachedFunction(const int cache_size, const std::function<double(double)>& f, const std::function<double(double)>& inv) : FunctionHolder(f, inv)
    {
        cache_func(cache_size);
    }
    void CachedFunction::cache_func(const int cache_size)
    {
        for (int i = 0; i < cache_size; i++)
        {
            _func_cache.emplace_back(_func(static_cast<double>(i)), _func(static_cast<double>(-i)));
        }
    }

    const CachedFunction CachedFunction::SIN(360, 
    [](double x) { return sin(x * M_PI / 180); }, 
    [](double y) { return asin(y) * 180 / M_PI; });

    const CachedFunction CachedFunction::COS(360, 
    [](double x) { return cos(x * M_PI / 180); }, 
    [](double y) { return acos(y) * 180 / M_PI; });

    

    #pragma endregion
    #pragma region LinearFunction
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

#pragma endregion
    #pragma region ExponentialFunction
    ExponentialFunction::ExponentialFunction(const double a)
    : FunctionHolder([a](double x) {return pow(a, x);}, [a](double y) { return log_ab(a, y);})
    {
    }
    ExponentialFunction ExponentialFunction::From2PointsAbs(const int start_speed, const int max_speed, const double distance_cm)
    {
        return ExponentialFunction(pow(std::abs(max_speed) - std::abs(start_speed), 1.0 / std::abs(distance_cm)));
    }
#pragma endregion
#pragma region PowerFunction
    PowerFunction::PowerFunction(const double a)
    : FunctionHolder([a](double x) {return pow(x, a);}, [a](double y) { return pow(y, 1 / a);})
    {
    }
    PowerFunction PowerFunction::From2PointsAbs(const int start_speed, const int max_speed, const double distance_cm)
    {
        return PowerFunction(log_ab(std::abs(distance_cm), std::abs(max_speed) - std::abs(start_speed)));
    }
#pragma endregion
#pragma endregion
#pragma region Random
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
        std::uniform_int_distribution<> dist(start, end);
        return dist(_gen);
    }
    double Random::GetDouble(const double start, const double end) const
    {
        std::uniform_real_distribution<> dist(start, end);
        return dist(_gen);
    }
#pragma endregion
}