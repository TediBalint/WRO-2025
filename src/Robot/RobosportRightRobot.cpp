#include "RobosportRightRobot.h"
#include "EV3Fast/Color/Color.h"
#include "EV3Fast/Funcs.h"
#include "EV3Fast/Devices/Motors/Mediummotor.h"
#include <cmath>
#include "Movements/TurnOneWheelHandlers/TurnOneWheelLinearRightRobot.h"
#include "Movements/TurnTwoWheelHandlers/TurnTwoWheelLinearRightRobot.h"

namespace robot
{
    RobosportRightRobot::RobosportRightRobot
    (
        const std::string &left_motor_port, const std::string &right_motor_port, 
        const std::string &util_motor1_port, const std::string &util_motor2_port, 
        const std::string &left_color_sensor_port, const std::string &right_color_sensor_port, 
        const std::string &gyro_sensor_port, const std::string& touch_sensor_port,
        const std::string &rear_color_sensor_port
    )
    : Robot(left_motor_port, right_motor_port, left_color_sensor_port, right_color_sensor_port, gyro_sensor_port, rear_color_sensor_port),
    RobosportUtilityMotors(util_motor1_port, util_motor2_port), touchSensor(touch_sensor_port)
    {
        leftColorSensor.SetMax(400);
        rightColorSensor.SetMax(400);
        utilMotor1.set_polarity(ev3fast::MediumMotor::POLARITY_INVERSED);
        SetTurnOneWheelHandler<TurnOneWheelLinearRightRobot>();
        SetTurnTwoWheelHandler<TurnTwoWheelLinearRightRobot>();
    }

    RobosportRightRobot::RobosportRightRobot
    (
        const std::string &left_motor_port, const std::string &right_motor_port,
        const std::string &util_motor1_port, const std::string &util_motor2_port,
        const std::string &gyro_sensor_port, const std::string &touch_sensor_port,
        const std::string &rear_color_sensor_port
    )
    : Robot(left_motor_port, right_motor_port, "", "", gyro_sensor_port, rear_color_sensor_port),
    RobosportUtilityMotors(util_motor1_port, util_motor2_port), touchSensor(touch_sensor_port)
    {
        utilMotor1.set_polarity(ev3fast::MediumMotor::POLARITY_INVERSED);
        SetTurnOneWheelHandler<TurnOneWheelLinearRightRobot>();
        SetTurnTwoWheelHandler<TurnTwoWheelLinearRightRobot>();
    }

    void RobosportRightRobot::UtilityControl()
    {
        utilMotor1.run_forever(_SENDSPEED);
        while (true)
        {
            int abs_mod = std::abs(gyroSensor.get_angle()) % 360; 
            if(abs_mod > 110 && abs_mod < 200)
            {
                utilMotor1.stop();
                ev3fast::sleep(0.3);
            }
            else if(gyroSensor.get_angle() > 10)
            {
                utilMotor1.run_forever(_SENDSPEED);
            }
            else
            {
                utilMotor1.run_forever(_SENDSPEED);
            }

        }
    }
    void RobosportRightRobot::UtilityControlAgaintsBlack()
    {
        utilMotor1.run_forever(_SENDSPEED);
        while (true)
        {
            utilMotor1.run_forever(_SENDSPEED);
        }
    }
}
