#ifndef ROBOSPORTRIGHTROBOT_H
#define ROBOSPORTRIGHTROBOT_H 

#include "Robot.h"
#include "RobosportUtilityMotors.h"
#include "EV3Fast/Devices/Sensors/TouchSensor.h"

namespace robot
{
    class RobosportRightRobot : public Robot, public RobosportUtilityMotors
    {
        public:
            RobosportRightRobot
            (
                const std::string& left_motor_port, const std::string& right_motor_port,
                const std::string& util_motor1_port, const std::string& util_motor2_port,
                const std::string& left_color_sensor_port, const std::string& right_color_sensor_port,
                const std::string& gyro_sensor_port, const std::string& touch_sensor_port,
                const std::string& rear_color_sensor_port = ""
            );
            RobosportRightRobot
            (
                const std::string& left_motor_port, const std::string& right_motor_port,
                const std::string& util_motor1_port, const std::string& util_motor2_port,
                const std::string& gyro_sensor_port, const std::string& touch_sensor_port, 
                const std::string& rear_color_sensor_port = ""
            );
            void UtilityControl();
            void UtilityControlAgaintsBlack();

            ev3fast::TouchSensor touchSensor;            

        private: 
            const int _SENDSPEED = 1500;


    };
}


#endif // !ROBOSPORTRIGHTROBOT_H