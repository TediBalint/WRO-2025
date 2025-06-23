#ifndef ROBOMISSIONROBOT_H
#define ROBOMISSIONROBOT_H

#include "Robot.h"
#include "RobomissionUtilityMotors.h"

namespace robot
{
    class RobomissionRobot : public Robot, public RobomissionUtilityMotors
    {
        public:
            RobomissionRobot
            (
                const std::string& left_motor_port, const std::string& right_motor_port,
                const std::string& grabber_motor_port, const std::string& lifter_motor_port,
                const std::string& left_color_sensor_port, const std::string& right_color_sensor_port,
                const std::string& gyro_sensor_port, const std::string& rear_color_sensor_port = ""
            );
    };
}


#endif // ROBOMISSIONROBOT_H