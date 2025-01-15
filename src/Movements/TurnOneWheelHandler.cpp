#include "EV3Fast/Devices/Motors/Mediummotor.h"
#include "TurnOneWheelHandler.h"
#include <cmath>

namespace robot
{
    TurnOneWheelHandler::TurnOneWheelHandler(Robot &robot)
    : _robot(robot)
    {
    }

    void TurnOneWheelHandler::TurnLeftOneWheel(const int speed, const int degrees, const bool stop)
    {
        turn_degrees_one_wheel(_robot.rightMotor, speed, degrees, stop, ev3fast::MediumMotor::_RIGHT_MOTOR_SIGN);
    }

    void TurnOneWheelHandler::TurnRightOneWheel(const int speed, const int degrees, const bool stop)
    {
        turn_degrees_one_wheel(_robot.leftMotor,  speed, degrees, stop, ev3fast::MediumMotor::_LEFT_MOTOR_SIGN);
    }

    void TurnOneWheelHandler::TurnToAngleWithRightWheel(const int speed, const int angle, const bool stop)
    {
        TurnLeftOneWheel(speed, -(angle - _robot.gyroSensor.get_angle()), stop);
    }

    void TurnOneWheelHandler::TurnToAngleWithLeftWheel(const int speed, const int angle, const bool stop)
    {
        TurnRightOneWheel(speed, -(angle - _robot.gyroSensor.get_angle()), stop);
    }

    void TurnOneWheelHandler::TurnToNextLeftAngleWithLeftWheel(const int speed, const int round_angle, const bool stop)
    {
        TurnToAngleWithLeftWheel(speed, _robot.gyroSensor.get_next_angle(-round_angle), stop);
    }

    void TurnOneWheelHandler::TurnToNextRightAngleWithLeftWheel(const int speed, const int round_angle, const bool stop)
    {
        TurnToAngleWithLeftWheel(speed, _robot.gyroSensor.get_next_angle(round_angle), stop);
    }

    void TurnOneWheelHandler::TurnToNextLeftAngleWithRightWheel(const int speed, const int round_angle, const bool stop)
    {
        TurnToAngleWithRightWheel(speed, _robot.gyroSensor.get_next_angle(-round_angle), stop);
    }

    void TurnOneWheelHandler::TurnToNextRightAngleWithRightWheel(const int speed, const int round_angle, const bool stop)
    {
        TurnToAngleWithRightWheel(speed, _robot.gyroSensor.get_next_angle(round_angle), stop);
    }

    void TurnOneWheelHandler::turn_degrees_one_wheel(ev3fast::MediumMotor &motor, int speed, int degrees, const int motor_sign, const bool stop)
    {
        const int speed_sign = prepare(speed, degrees);
        if(stop)
        {
            turn_degrees_signed(motor, speed, degrees, speed_sign, motor_sign);
        }
        else
        {
            turn_degrees_stop_false(motor, speed, degrees, speed_sign, motor_sign);
        }
    }

    int TurnOneWheelHandler::get_gyro_diff(const int target_angle, const int speed_sign, const int motor_sign) const
    {
        return (target_angle - _robot.gyroSensor.get_angle()) * motor_sign * speed_sign;
    }

    int TurnOneWheelHandler::get_target_angle(const int degrees, const int speed_sign, const int motor_sign) const
    {
        return _robot.gyroSensor.get_angle() + degrees * motor_sign * speed_sign;
    }

    void TurnOneWheelHandler::turn_degrees_stop_false(ev3fast::MediumMotor &motor, const int speed, const int degrees, const int speed_sign, const int motor_sign)
    {
        const int target_angle = get_target_angle(degrees, speed_sign, motor_sign);
        motor.run_forever(speed * speed_sign);
        while (get_gyro_diff(target_angle, speed_sign, motor_sign) > 0)
        {
        }        
    }
    int TurnOneWheelHandler::prepare(int &speed, int &degrees)
    {
        _robot.ResetPosition();
        _robot.SetRamp(100, 100);
        _robot.SetStopAction(ev3fast::MediumMotor::STOP_ACTION_COAST);
        int speed_sign = 1;
        if(speed < 0 || degrees < 0)
        {
            speed_sign = -1;
            speed = abs(speed);
            degrees = abs(degrees);
        }
        return speed_sign;
    }

}