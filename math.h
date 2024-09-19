#pragma once

#include <functional>
#include <vector>
#include <utility>
#include <random>
#include <cmath>

namespace math
{

#pragma region Other Functions
inline double log_ab(const double a, const double b)
{
    return std::log(b) / std::log(a);
}
#pragma endregion
#pragma region Function Classes
class FunctionHolder 
{
    public:
        FunctionHolder(const std::function<double(double)>& f, const std::function<double(double)>& inv);
        virtual ~FunctionHolder() = default;
        virtual inline double Func(double x) const
        {
            return _func(x);
        }
        inline double Inverse(double x) const
        {
            return _inverse(x);
        }

    protected:
        const std::function<double(double)> _func;
    private:
        const std::function<double(double)> _inverse;
};
class CachedFunction : public FunctionHolder
{
    public:
        CachedFunction(const int cache_size, const std::function<double(double)>& f,const std::function<double(double)>& inv);

        virtual inline double Func(double x) const override
        {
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

    private:
        std::vector<std::pair<double, double>> _func_cache;
        void cache_func(const int cache_size);
        
};
class LinearFunction : public FunctionHolder
{
    public:
        LinearFunction(const double m, const double b);
        static LinearFunction From2PointsAbs(const double x1, const double x2, const double y1, const double y2);
        static LinearFunction From2PointsMaxSlope(const double x1, const double x2, const double y1, const double y2, const double max_slope);
};
class ExponentialFunction : public FunctionHolder
{
    public:
        ExponentialFunction(const double a);
        static ExponentialFunction From2PointsAbs(const int start_speed, const int max_speed, const double distance_cm);
};
class PowerFunction : public FunctionHolder
{
    public:
        PowerFunction(const double a);
        static PowerFunction From2PointsAbs(const int start_speed, const int max_speed, const double distance_cm);
};


#pragma endregion
class Random
{
    public:
        Random();
        static Random& GetInstance();
        int GetInt(const int start, const int end) const;
        double GetDouble(const double start, const double end) const;
    
    private:
        std::random_device _rd;
        mutable std::mt19937 _gen;

        static Random _instance;


};
}
