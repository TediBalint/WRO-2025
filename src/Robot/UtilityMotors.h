#ifndef UTILITYMOTORS_H
#define UTILITYMOTORS_H

#include <string>           
#include "EV3Fast/Devices/Motors/MediumMotor.h"   

namespace robot
{
    class UtilityMotors
    {
        public:
            static constexpr int _LIFTER_MAX = 420;
            static constexpr int _LIFTER_MIN = 30;
            static constexpr int _GRABBER_MAX = 130;
            static constexpr int _GRABBER_MIN = 15;
            static constexpr int _GRAB_POS = 30;

            static constexpr int _DEFAULT_GRABBER_SPEED = 500;
            static constexpr int _DEFAULT_HOLD_SPEED = 300;
            static constexpr int _DEFAULT_LIFT_SPEED = 800;
            
            ev3fast::MediumMotor lifterMotor;
            ev3fast::MediumMotor grabberMotor;
            UtilityMotors(const std::string& grabber_port, const std::string& lifter_port);

            void lift(const int position, const bool wait = true, const int speed_sp = _DEFAULT_LIFT_SPEED);
            void grab(const int speed_sp = _DEFAULT_GRABBER_SPEED, const int hold_speed = _DEFAULT_HOLD_SPEED);
            void release(const int position, const int speed_sp = _DEFAULT_GRABBER_SPEED, const bool wait = true);
            void grabber_move(const int position, const int speed_sp = _DEFAULT_GRABBER_SPEED, const bool wait = true);
        protected:
            void reset();
    };
}

#endif // UTILITYMOTORS_H