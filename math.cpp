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

    LinearFunction LinearFunction::FromAccelerationParams(const int start_speed, const int max_speed, const double distance_cm)
    {
        const double MAX_ACCELERATION = 175.0;
        return LinearFunction(std::min(MAX_ACCELERATION, static_cast<double>(abs(max_speed) - abs(start_speed)) / abs(distance_cm)), abs(start_speed));
    }

#pragma endregion
    #pragma region ExponentialFunction
    ExponentialFunction::ExponentialFunction(const double a)
    : FunctionHolder([a](double x) {return pow(a, x);}, [a](double y) { return log_ab(a, y);})
    {
    }
    ExponentialFunction ExponentialFunction::FromAccelerationParams(const int start_speed, const int max_speed, const double distance_cm)
    {
        return ExponentialFunction(pow(abs(max_speed) - abs(start_speed), 1.0 / abs(distance_cm)));
    }
#pragma endregion
#pragma region PowerFunction
    PowerFunction::PowerFunction(const double a)
    : FunctionHolder([a](double x) {return pow(x, a);}, [a](double y) { return pow(y, 1 / a);})
    {
    }
    PowerFunction PowerFunction::FromAccelerationParams(const int start_speed, const int max_speed, const double distance_cm)
    {
        return PowerFunction(log_ab(abs(distance_cm), abs(max_speed) - abs(start_speed)));
    }
#pragma endregion
#pragma endregion
    
}