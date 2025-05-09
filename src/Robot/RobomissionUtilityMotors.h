#ifndef ROBOMISSIONUTILITYMOTORS_H
#define ROBOMISSIONUTILITYMOTORS_H

#include <string>           
#include "EV3Fast/Devices/Motors/MediumMotor.h"   

namespace robot
{
    class RobomissionUtilityMotors
    {
        public:
            static constexpr int _LIFTER_MAX = 800;
            static constexpr int _LIFTER_MIN = 10;
            static constexpr int _GRABBER_MAX = 180;
            static constexpr int _GRABBER_MIN = 15;
            static constexpr int _GRAB_POS = 30;

            static constexpr int _DEFAULT_GRABBER_SPEED = 500;
            static constexpr int _DEFAULT_HOLD_SPEED = 300;
            static constexpr int _DEFAULT_LIFT_SPEED = 800;
            
            ev3fast::MediumMotor lifterMotor;
            ev3fast::MediumMotor grabberMotor;
            RobomissionUtilityMotors(const std::string& grabber_port, const std::string& lifter_port);

            void lift(const int position, const bool wait = true, const int speed_sp = _DEFAULT_LIFT_SPEED);
            void grab(const int speed_sp = _DEFAULT_GRABBER_SPEED, const int hold_speed = _DEFAULT_HOLD_SPEED);
            void release(const int position, const int speed_sp = _DEFAULT_GRABBER_SPEED, const bool wait = true);
            void grabber_move(const int position, const int speed_sp = _DEFAULT_GRABBER_SPEED, const bool wait = true);
        protected:
            void reset();
    };
}

#endif // !ROBOMISSIONUTILITYMOTORS_H