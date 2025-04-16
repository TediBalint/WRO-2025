#ifndef TURNONEWHEELNOGYRO_H
#define TURNONEWHEELNOGYRO_H

#include "Movements/TurnOneWheelHandler.h"
#include "Robot/Robot.h"

namespace robot
{
    class TurnOneWheelNoGyro : public TurnOneWheelHandler
    {
        public:
            TurnOneWheelNoGyro(Robot& robot);
        protected:
            void turn_degrees_signed(ev3fast::MediumMotor& motor, const int speed, const int degrees, const int speed_sign, const int motor_sign);
        private:
            int get_degree_diff(const int target_angle, const int speed_sign, const int motor_sign);
    };
}

#endif // TURNONEWHEELNOGYRO_H
