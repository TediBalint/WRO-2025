#ifndef TURNTWOWHEELLINEAR_H
#define TURNTWOWHEELLINEAR_H

#include "Movements/TurnTwoWheelHandler.h"
#include "Robot/Robot.h"

namespace robot
{
    class TurnTwoWheelLinear : public TurnTwoWheelHandler
    {
        public:
            TurnTwoWheelLinear(Robot& robot);
        protected:
            void turn_signed_degrees(const int speed, const int degrees, const int sign) override;
    };
}

#endif // TURNTWOWHEELLINEAR_H
