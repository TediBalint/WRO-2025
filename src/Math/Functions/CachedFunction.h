#ifndef CACHEDFUNCTION_H
#define CACHEDFUNCTION_H

#include <vector>     
#include <utility>
#include <functional>
#include <cmath>
#include "FunctionHolder.h"

namespace MathFunctions
{
    class CachedFunction : public FunctionHolder
    {
        public:
            CachedFunction(const int cache_size, const std::function<double(double)>& f,const std::function<double(double)>& inv, const bool instant_cache = true);

            virtual inline double Func(double x) const override
            {
                
                if(_func_cache.size() < std::abs(x)) fprintf(stderr, "x = %f out of index\n", x);
                if(x >= 0)
                {
                    return _func_cache[static_cast<int>(x)].first;
                }
                else
                {
                    return _func_cache[static_cast<int>(-x)].second;
                }
            }

            static const CachedFunction SIN;
            static const CachedFunction COS; 

        protected:
            void cache_func(const int cache_size);
        private:
            std::vector<std::pair<double, double>> _func_cache;
            
    };
}

#endif // CACHEDFUNCTION_H
