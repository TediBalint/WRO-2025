#include "TurnTwoWheelHandler.h"
#include <cmath>               

namespace robot
{
    TurnTwoWheelHandler::TurnTwoWheelHandler(Robot &robot)
    : _robot(robot)
    {
    }
    void TurnTwoWheelHandler::TurnToAngle(int speed, int target_angle, bool stop)
    {
        turn_degrees(speed, target_angle - _robot.gyroSensor.get_angle(), stop);
    }
    void TurnTwoWheelHandler::turn_degrees(int speed, int degrees, const bool stop)
    {
        int sign = prepare(speed, degrees);
        if(!stop)
        {
            turn_degrees_stop_false(speed, degrees, sign);
            return;
        }
        turn_signed_degrees(speed, degrees, sign);
    }
    void TurnTwoWheelHandler::turn_degrees_stop_false(const int speed, const int degrees, const int sign)
    {
        const double MOTOR_KP = 1.4;
        const int target_angle = _robot.gyroSensor.get_angle() + degrees * sign;
        while ((target_angle - _robot.gyroSensor.get_angle()) * sign > 0)
        {
            const int motor_diff = static_cast<int>(round(_robot.GetPositionDiffAngleAbs() * MOTOR_KP));
            _robot.RunBothMotors((speed + motor_diff) * sign, (speed - motor_diff) * sign);
        }
    }
    void TurnTwoWheelHandler::turn_to_next_angle(const int speed, const int round_angle, const bool stop)
    {
        TurnToAngle(speed, _robot.gyroSensor.get_next_angle(round_angle), stop);
    }
    int TurnTwoWheelHandler::get_target_angle(const int degrees, const int sign) const
    {
        return _robot.gyroSensor.get_angle() + degrees * sign;
    }
    int TurnTwoWheelHandler::get_gyro_diff(const int target_angle, const int sign) const
    {
        return (target_angle - _robot.gyroSensor.get_angle()) * sign;
    }
    int TurnTwoWheelHandler::prepare(int &speed, int &degrees)
    {
        _robot.ResetPosition();
        _robot.SetRamp(100, 100);
        _robot.SetStopAction(ev3fast::MediumMotor::STOP_ACTION_BRAKE);
        int sign = 1;
        if(speed < 0 || degrees < 0)
        {
            sign = -1;
            speed = abs(speed);
            degrees = abs(degrees);
        }
        return sign;
    }
}