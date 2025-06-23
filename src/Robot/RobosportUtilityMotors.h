#ifndef ROBOSPORTUTILITYMOTORS_H
#define ROBOSPORTUTILITYMOTORS_H

#include <string>
#include "EV3Fast/Devices/Motors/MediumMotor.h"



namespace robot
{
    class RobosportUtilityMotors
    {
        public:
            ev3fast::MediumMotor utilMotor1;
            ev3fast::MediumMotor utilMotor2;
            RobosportUtilityMotors(const std::string& util_motor1_port, const std::string& util_motor2_port = "");           
            void StartMotors();
    };
}

#endif // !ROBOSPORTUTILITYMOTORS_H
