#include "RobosportRobot.h"
#include "EV3Fast/Color/Color.h"
#include "EV3Fast/Funcs.h"
#include "EV3Fast/Devices/Motors/Mediummotor.h"
#include <cmath>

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
        leftColorSensor.SetMax(400);
        rightColorSensor.SetMax(400);
        utilMotor1.set_polarity(ev3fast::MediumMotor::POLARITY_INVERSED);
    }

    void RobosportRobot::UtilityControl()
    {
        utilMotor1.run_forever(_SENDSPEED);
        while (true)
        {
            if(gyroSensor.get_angle() > 10)
            {
                utilMotor1.run_forever(-400);
            }
            else
            {
                utilMotor1.run_forever(_SENDSPEED);
            }
        }
    }
    void RobosportRobot::UtilityControlAgaintsBlack()
    {
        utilMotor1.run_forever(_SENDSPEED);
        ev3fast::sleep(14);
        while (true)
        {
            ev3fast::sleep(6);
            utilMotor1.stop();
            ev3fast::sleep(6);
            utilMotor1.run_forever(_SENDSPEED);
        }
    }
}
