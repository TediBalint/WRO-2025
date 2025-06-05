#ifndef ROBOSPORTROBOT_H
#define ROBOSPORTROBOT_H 

#include "Robot.h"
#include "RobosportUtilityMotors.h"

namespace robot
{
    class RobosportRobot : public Robot, public RobosportUtilityMotors
    {
        public:
            RobosportRobot
            (
                const std::string& left_motor_port, const std::string& right_motor_port,
                const std::string& util_motor1_port, const std::string& util_motor2_port,
                const std::string& left_color_sensor_port, const std::string& right_color_sensor_port,
                const std::string& gyro_sensor_port, const std::string& rear_color_sensor_port = ""
            );
            void UtilityControl();
        private: 
            const int _SENDSPEED = 1500;

    };
}


#endif // !ROBOSPORTROBOT_H