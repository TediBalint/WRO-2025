#include "RobosportLeftRobot.h"
#include "Movements/TurnOneWheelHandlers/TurnOneWheelLinearLeftRobot.h"
#include "Movements/TurnTwoWheelHandlers/TurnTwoWheelLinearLeftRobot.h"

namespace robot
{
    RobosportLeftRobot::RobosportLeftRobot(const std::string &left_motor_port, const std::string &right_motor_port, const std::string &lifter_motor_port, const std::string &left_color_sensor_port, const std::string &right_color_sensor_port, const std::string &gyro_sensor_port, const std::string &rear_color_sensor_port)
    : Robot(left_motor_port, right_motor_port, left_color_sensor_port, right_color_sensor_port, gyro_sensor_port, rear_color_sensor_port), lifterMotor(lifter_motor_port)
    {
        SetTurnOneWheelHandler<TurnOneWheelLinearLeftRobot>();
        SetTurnTwoWheelHandler<TurnTwoWheelLinearLeftRobot>();
    }
}