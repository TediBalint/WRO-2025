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
    #pragma region LinearFunction

    LinearFunction::LinearFunction(const double m, const double b) 
    : FunctionHolder([m,b](double x) { return m * x + b;}, [m,b](double y) { return (y - b)/ m;})
    {
    }

    LinearFunction LinearFunction::FromAccelerationParams(const int start_speed, const int max_speed, const double distance_cm)
    {
        const double MAX_ACCELERATION = 175.0;
        fprintf(stderr, "%f\n", static_cast<double>(abs(max_speed) - abs(start_speed)) / abs(distance_cm));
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
#pragma endregion

#pragma region Smoothener Implementations
    #pragma region LinearSmoothener
    LinearSmoothener::LinearSmoothener(std::vector<double> &data, const int skip_count) 
    : VectorSmoothener<LinearSmoothener>(data, skip_count)
    {
    }
    void LinearSmoothener::linear_regression(const std::vector<double>& x, const std::vector<double>& y, double &slope, double &intercept)
    {
        const int n = x.size();
        const double sum_x = accumulate(x.begin(), x.end(), 0.0);
        const double sum_y = accumulate(y.begin(), y.end(), 0.0);
        double sum_xy = 0.0;
        double sum_x2 = 0.0;

        for (int i = 0; i < n; i++)
        {
            sum_xy += x[i] * y[i];
            sum_x2 += x[i] * x[i];
        }
        fprintf(stderr, "n: %d sum_x: %f sum_y: %f sum_xy: %f sum_x2: %f\n", n, sum_x, sum_y, sum_xy, sum_x2);
        slope = (n * sum_xy - sum_x * sum_y) / (n * sum_x2 - sum_x * sum_x);
        intercept = (sum_y - slope * sum_x) / n;        
    }
    void LinearSmoothener::Smoothen()
    {
        std::vector<double> x;
        std::vector<double> y;

        for (int i = _skip_count; i < _data.size(); i++)
        {
            x.push_back(i);
            y.push_back(_data[i]);
        }

        double slope, intercept;
        linear_regression(x, y, slope, intercept);
        // fprintf(stderr, "slope: %f intercept: %f\n", slope, intercept);

        for (int i = _skip_count; i < _data.size(); i++)
        {
            _data[i] = std::max(0.0, slope * i + intercept);
        }
    }
   
    #pragma endregion
    #pragma region MovingAvrageSmoothener
    MovingAvrageSmoothener::MovingAvrageSmoothener(std::vector<double> &data, const int skip_count) 
    : VectorSmoothener(data, skip_count) 
    {
    }
    void MovingAvrageSmoothener::Smoothen()
    {
        std::vector<double> smoothed_data(_data.size(), 0.0);
        const int half_window = WINDOW_SIZE / 2;

        for (int i = _skip_count; i < _data.size(); ++i) {
            int count = 0;
            double sum = 0.0;

            for (int j = -half_window; j <= half_window; ++j) {
                int idx = i + j;
                if (idx >= 0 && idx < _data.size()) {
                    sum += _data[idx];
                    ++count;
                }
            }

            smoothed_data[i] = sum / count;
        }
        _data = smoothed_data;
    }
#pragma endregion
#pragma endregion
    
}