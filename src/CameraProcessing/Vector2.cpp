#include "Vector2.h"
#include <cmath>

namespace CameraProcessing
{
    Vector2::Vector2(const double x, const double y)
    : X(x), Y(y)
    {
    }
    Vector2::Vector2(const double x)
    : X(x), Y(x)
    {
    }
    Vector2::Vector2(const std::pair<const double, const double> pair)
    : X(pair.first), Y(pair.second)
    {
    }
    Vector2 Vector2::Abs() const
    {
        return Vector2(std::abs(X), std::abs(Y));
    }
    void Vector2::Add(const Vector2 v2)
    {
        X += v2.X;
        Y += v2.Y;
    }
    void Vector2::Add(const double x, const double y)
    {
        X += x;
        y += y;
    }
    double Vector2::ACos() const
    {
        return std::asin(X/Length());
    }
    double Vector2::ASin() const
    {
        return std::asin(Y/Length());
    }
    double Vector2::ATan() const
    {
        return std::atan(Y/X);
    }
    double Vector2::Length() const
    {
        std::sqrt(X * X + Y * Y);
    }
}
