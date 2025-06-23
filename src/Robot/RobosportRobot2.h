#ifndef ROBOSPORTROBOT2_H
#define ROBOSPORTROBOT2_H 

#include "Robot.h"
#include "EV3Fast/Devices/Motors/Largemotor.h"

namespace robot
{
    class RobosportRobot2 : public Robot
    {
        public:
            RobosportRobot2
            (
                const std::string& left_motor_port, const std::string& right_motor_port,
                const std::string& large_motor_port,
                const std::string& left_color_sensor_port, const std::string& right_color_sensor_port,
                const std::string& gyro_sensor_port, const std::string& rear_color_sensor_port = ""
            );

            ev3fast::LargeMotor lifterMotor;
        

    };
}


#endif // !ROBOSPORTROBOT2_H