#ifndef TURNTWOWHEELLINEARLEFTROBOT_H
#define TURNTWOWHEELLINEARLEFTROBOT_H

#include "Movements/TurnTwoWheelHandler.h"
#include "Robot/Robot.h"

namespace robot
{
    class TurnTwoWheelLinearLeftRobot : public TurnTwoWheelHandler
    {
        public:
            TurnTwoWheelLinearLeftRobot(Robot& robot);
        protected:
            void turn_signed_degrees(const int speed, const int degrees, const int sign) override;
    };
}

#endif // TurnTwoWheelLinearLeftRobot
