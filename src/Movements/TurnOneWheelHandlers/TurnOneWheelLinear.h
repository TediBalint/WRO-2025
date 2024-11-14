#ifndef TURNONEWHEELLINEAR_H
#define TURNONEWHEELLINEAR_H

#include "Movements/TurnOneWheelHandler.h"
#include "Robot/Robot.h"

namespace robot
{
    class TurnOneWheelLinear : public TurnOneWheelHandler
    {
        public:
            TurnOneWheelLinear(Robot& robot);
        protected:
            void turn_degrees_signed(ev3fast::MediumMotor& motor, const int speed, const int degrees, const int speed_sign, const int motor_sign);
    };
}

#endif // TURNONEWHEELLINEAR_H
