#include "LinearSpline.h"
#include <utility>
#include <cmath>
#include <iostream>

namespace MathFunctions
{
    LinearSpline::LinearSpline(std::vector<std::pair<int, double>> points)
    : CachedFunction(_CACHE_SIZE, [this](double x) 
    {
        int max_x = 0;
        for (const std::pair<int, LinearFunction>& p: this->_funcs)
        {
            max_x = std::max(p.first, max_x);
            if(x <= p.first) return p.second.Func(x);
        }
        if(this->_funcs.find(max_x) != this->_funcs.end()) return this->_funcs[max_x].Func(x);      
        return 0.0;
    
    }, [] (double x) {return x;}, false)
    {
        if(points.size() == 0) std::cerr << "WARNING: LINEAR SPLINE EXISTS WITHOUT POINTS\n"; 
        else if(points.size() < 2) points.emplace(points.begin(), 0, 0.0);
        for (int i = 0; i < points.size()-1; i++)
        {
            LinearFunction linear_func = LinearFunction::From2PointsAbs
            (
                static_cast<double>(points[i].first),
                static_cast<double>(points[i+1].first), 
                points[i].second,
                points[i+1].second
            );
            _funcs.insert({points[i+1].first, linear_func});
        }
        cache_func(_CACHE_SIZE);
    }
}