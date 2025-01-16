#include "TurnOneWheelNoGyro.h"

namespace robot
{
    TurnOneWheelNoGyro::TurnOneWheelNoGyro(Robot &robot)
    : TurnOneWheelHandler(robot)
    {
    }
    void TurnOneWheelNoGyro::turn_degrees_signed(ev3fast::MediumMotor &motor, const int speed, const int degrees, const int speed_sign, const int motor_sign)
    {
        motor.reset_position();
        const int SLOWDOWNDEGREE = std::min(static_cast<int>(std::abs(static_cast<double>(degrees)) / 3.0 * 2.65), 30);
        const int MIN_SPEED = 55;
        const int ERROR_MARGIN = 1;

        const int target_angle = degrees * ev3fast::MediumMotor::_DEGREE_TO_CM;
        
        motor.run_forever(speed * speed_sign * motor_sign);
        while (get_gyro_diff(target_angle, speed_sign, motor_sign) > SLOWDOWNDEGREE)
        // return (target_angle - _robot.gyroSensor.get_angle()) * motor_sign * speed_sign;
        {
        }
        MathFunctions::LinearFunction func = MathFunctions::LinearFunction::From2PointsAbs(static_cast<double>(std::abs(target_angle - _robot.gyroSensor.get_angle())), 0.0, static_cast<double>(motor.get_speed()), static_cast<double>(MIN_SPEED));
        while (true)
        {
            const int gyro_diff = get_gyro_diff(target_angle, speed_sign, motor_sign);
            if(gyro_diff < ERROR_MARGIN)
            {
                motor.stop();
                break;
            }
            motor.run_forever(static_cast<int>(func.Func(static_cast<double>(std::abs(gyro_diff))) * speed_sign));
        }
        motor.wait_until_not_moving2();   
    }
    int TurnOneWheelNoGyro::get_degree_diff(const int target_angle, const int speed_sign, const int motor_sign)
    {
        return 0;
    }
}