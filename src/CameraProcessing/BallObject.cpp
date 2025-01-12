#include "BallObject.h"
#include <cmath>

namespace CameraProcessing
{
    BallObject::BallObject(std::pair<double, double> position, std::pair<double, double> velocity, const bool is_yellow)
    : _position(position), _velocity(velocity), _is_yellow(is_yellow)
    {
    }

    std::pair<double,double> BallObject::GetPosPrediction(double time) const
    {
        const double T_SQUARE = time * time;
        const double velocityMagnitude = std::sqrt(_velocity.first * _velocity.first + _velocity.second * _velocity.second);

        const double decelX = (_velocity.first / velocityMagnitude) * _AVG_DECELERATION;
        const double decelY = (_velocity.second / velocityMagnitude) * _AVG_DECELERATION;

        const double newX = _position.first + _velocity.first * time + 0.5 * decelX * T_SQUARE;
        const double newY = _position.second + _velocity.second * time + 0.5 * decelY * T_SQUARE;

        return std::make_pair(newX, newY);
    }
}