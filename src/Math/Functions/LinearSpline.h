#ifndef LINEARSPLINE_H
#define LINEARSPLINE_H

#include <map>
#include <vector>
#include "LinearFunction.h"
#include "CachedFunction.h"


namespace MathFunctions
{
    class LinearSpline : public CachedFunction
    {
        public:
            LinearSpline(std::vector<std::pair<int, double>> points);
            // LinearSpline(std::map<int, LinearFunction> funcs);
        private:
            std::map<int, LinearFunction> _funcs;
            constexpr static int _CACHE_SIZE = 1500;
    };
} 


#endif // !LINEARSPLINE_H