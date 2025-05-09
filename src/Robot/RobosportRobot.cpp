#include "RobosportRobot.h"


namespace robot
{
    RobosportRobot::RobosportRobot
    (
        const std::string &left_motor_port, const std::string &right_motor_port, 
        const std::string &util_motor1_port, const std::string &util_motor2_port, 
        const std::string &left_color_sensor_port, const std::string &right_color_sensor_port, 
        const std::string &gyro_sensor_port, const std::string &rear_color_sensor_port
    )
    : Robot(left_motor_port, right_motor_port, left_color_sensor_port, right_color_sensor_port, gyro_sensor_port, rear_color_sensor_port),
    RobosportUtilityMotors(util_motor1_port, util_motor2_port)
    {
        
    }
    
}
