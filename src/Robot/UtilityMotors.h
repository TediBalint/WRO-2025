#ifndef UTILITYMOTORS_H
#define UTILITYMOTORS_H

#include <string>           
#include "EV3Fast/Devices/Motors/MediumMotor.h"   

namespace robot
{
    class UtilityMotors
    {
        public:
            static constexpr int _LIFTER_MAX = 0;
            static constexpr int _LIFTER_MIN = 0;
            static constexpr int _GRABBER_MAX = 0;
            static constexpr int _GRABBER_MIN = 0;
            static constexpr int _GRAB_POS = 80;
            
            ev3fast::MediumMotor lifterMotor;
            ev3fast::MediumMotor grabberMotor;
            UtilityMotors(const std::string& grabber_port, const std::string& lifter_port);

            void lift(const int position, const bool wait = true, const int speed_sp = 800);
            void grab(const int speed_sp = 800, const int hold_speed = 400);
            void release(const int position, const int speed_sp = 800, const bool wait = true);
        protected:
            void reset();
        private:
            void grabber_move(const int position, const int speed_sp, const bool wait);
    };
}

#endif // UTILITYMOTORS_H