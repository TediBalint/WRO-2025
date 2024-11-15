#ifndef TURNTWOWHEELHANDLER_H
#define TURNTWOWHEELHANDLER_H

#include "Robot/Robot.h"      
#include "Robot/Sensors.h"   

namespace robot
{
    class Robot;

    class TurnTwoWheelHandler
    {
        public:
            TurnTwoWheelHandler(Robot& robot);
            virtual ~TurnTwoWheelHandler() = default;
            inline void TurnLeft(const int speed, const int degrees, const bool stop = true){turn_degrees(speed, -degrees, stop);}
            inline void TurnRight(const int speed, const int degrees, const bool stop = true){turn_degrees(speed, degrees, stop);}
            void TurnToAngle(int speed, int target_angle, bool stop = true);

            inline void TurnToNextAngleLeft(const int speed, const int angle, const bool stop = true){turn_to_next_angle(speed, -angle, stop);}
            inline void TurnToNextAngleRight(const int speed, const int angle, const bool stop = true){turn_to_next_angle(speed, angle, stop);}

        protected:

            // SPEED & DEGREES ARE BOTH POSITIVE, SIGN IS + FOR RIGHT - FOR LEFT
            virtual void turn_signed_degrees(const int speed, const int degrees, const int sign) = 0;
            void turn_degrees(int speed, int degrees, const bool stop);
            void turn_degrees_stop_false(const int speed, const int degrees, const int sign);
            void turn_to_next_angle(const int speed, const int round_angle, const bool stop);

            int get_target_angle(const int degrees, const int sign) const;
            int get_gyro_diff(const int target_angle, const int sign) const;

            int prepare(int& speed, int& degrees);
            Robot& _robot;

    };
}

#endif // TURNTWOWHEELHANDLER_H