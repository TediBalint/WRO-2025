#ifndef TURNTWOWHEELPID_H
#define TURNTWOWHEELPID_H

#include "Movements/TurnTwoWheelHandler.h"
#include "Robot/Robot.h"

namespace robot
{
    class TurnTwoWheelPid : public TurnTwoWheelHandler
    {
        public:
            TurnTwoWheelPid(Robot& robot);
        protected:
            void turn_signed_degrees(const int speed, const int degrees, const int sign) override;
    };
}

#endif // TURNTWOWHEELPID_H