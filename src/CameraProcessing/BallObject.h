#ifndef BALLOBJECT_H
#define BALLOBJECT_H

#include <utility>

namespace CameraProcessing
{
    class BallObject
    {
        public:
            BallObject(std::pair<double, double> position, std::pair<double, double> velocity, const bool is_yellow);
            std::pair<double, double> GetPosPrediction(double time) const;
        private:
            std::pair<double, double> _position;
            std::pair<double, double> _velocity;
            const bool _is_yellow;

            constexpr static double _AVG_DECELERATION = 0.1; // simple modell, deceleration value if positive
            constexpr static double _RADIUS = 5.0; // in cm
    };
}

#endif // !BALLOBJECT_H