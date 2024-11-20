#include "CachedFunction.h"

namespace MathFunctions
{
    CachedFunction::CachedFunction(const int cache_size, const std::function<double(double)>& f, const std::function<double(double)>& inv, const bool instant_cache) : FunctionHolder(f, inv)
    {
        if(instant_cache) cache_func(cache_size);
    }
    void CachedFunction::cache_func(const int cache_size)
    {
        _func_cache.clear();
        fprintf(stderr, "caching func...\n");
        for (int i = 0; i < cache_size; i++)
        {
            _func_cache.emplace_back(_func(static_cast<double>(i)), _func(static_cast<double>(-i)));
        }
        fprintf(stderr, "finished caching func\n");
    }

    const CachedFunction CachedFunction::SIN(360, 
    [](double x) { return sin(x * M_PI / 180); }, 
    [](double y) { return asin(y) * 180 / M_PI; });

    const CachedFunction CachedFunction::COS(360, 
    [](double x) { return cos(x * M_PI / 180); }, 
    [](double y) { return acos(y) * 180 / M_PI; });
}