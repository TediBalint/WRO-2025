#pragma once

#include <functional>
#include <vector>
#include <utility>
#include <cmath>

namespace math
{

#pragma region Other Functions
inline double log_ab(const double a, const double b)
{
    return log(b) / log(a);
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
class LinearFunction : public FunctionHolder
{
    public:
        LinearFunction(const double m, const double b);
        static LinearFunction FromAccelerationParams(const int start_speed, const int max_speed, const double distance_cm);
};
class ExponentialFunction : public FunctionHolder
{
    public:
        ExponentialFunction(const double a);
        static ExponentialFunction FromAccelerationParams(const int start_speed, const int max_speed, const double distance_cm);
};
class PowerFunction : public FunctionHolder
{
    public:
        PowerFunction(const double a);
        static PowerFunction FromAccelerationParams(const int start_speed, const int max_speed, const double distance_cm);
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

#pragma endregion
#pragma region Smoothener Classes
template <typename Derived>
class VectorSmoothener
{
    public:
        VectorSmoothener(std::vector<double>& data, const int skip_count);
        void Apply();

    protected:
        std::vector<double>& _data;
        const int _skip_count;
        virtual void Smoothen() = 0;
            

};

template <typename Derived>
VectorSmoothener<Derived>::VectorSmoothener(std::vector<double>& data, int skip_count)
: _data(data), _skip_count(skip_count)
{
    
    
}
template <typename Derived>
void VectorSmoothener<Derived>::Apply()
{
    static_cast<Derived*>(this)->Smoothen();
}

class LinearSmoothener : public VectorSmoothener<LinearSmoothener>
{
    public:
        LinearSmoothener(std::vector<double>& data, const int skip_count);
        void Smoothen() override;

    private:
        void linear_regression(const std::vector<double>& x, const std::vector<double>& y, double& slope, double& intercept);
};

class MovingAvrageSmoothener : public VectorSmoothener<MovingAvrageSmoothener>
{
    public:
        MovingAvrageSmoothener(std::vector<double>& data, const int skip_count);
        void Smoothen() override;

    private:
        static constexpr int WINDOW_SIZE = 5;
};

template <typename Smoothener>
class MatrixSmoothener
{
public:
    MatrixSmoothener(std::vector<std::vector<double>>& matrix, int skip_count);

private:
    std::vector<std::vector<double>>& _matrix;
    int _skip_count;
    void ApplySmoothener();
};

template <typename Smoothener>
MatrixSmoothener<Smoothener>::MatrixSmoothener(std::vector<std::vector<double>>& matrix, const int skip_count)
    : _matrix(matrix), _skip_count(skip_count)
{
    ApplySmoothener();  
}

template <typename Smoothener>
void MatrixSmoothener<Smoothener>::ApplySmoothener()
{
    for (auto& vector : _matrix)
    {
        Smoothener smoothener(vector, _skip_count);
        smoothener.Apply();
        
    }
}
#pragma endregion
}
