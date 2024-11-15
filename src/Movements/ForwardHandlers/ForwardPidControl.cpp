#include "ForwardPidControl.h"
#include "Math/Functions/LinearFunction.h"
#include "MotorControl/PidController.h"
#include <cmath>

namespace robot
{
    ForwardPIDControl::ForwardPIDControl(Robot &robot) : ForwardHandler(robot)
    {
    }
    void ForwardPIDControl::Acceleration(int start_speed, int max_speed, double distance_cm, const int target_angle)
    {
        const int sign = prepare(start_speed, max_speed, distance_cm);
        MathFunctions::LinearFunction speed_func = get_accel_speed_func(start_speed, max_speed, distance_cm);
        MotorControl::PIDController pid(1.5, 0.4, 0.04, target_angle);
        MathFunctions::LinearFunction correction_weight_func(0, 1);

        while (true)
        {
            const double avg_pos = _robot.GetAbsPositionSumCm() / 2;
            if(avg_pos >= distance_cm)
            {
                break;
            }
            const int correction = static_cast<int>(std::min(1.0, correction_weight_func.Func(static_cast<double>(_robot.GetSpeedAbsAvg()))) * pid.GetCorrection(static_cast<double>(_robot.GetPositionDiffAngle())));
            const int speed = static_cast<int>(speed_func.Func(avg_pos)) * sign;
            _robot.RunBothMotors(speed, speed);
        }
        
    }
    void ForwardPIDControl::ForwardMiddle(int speed, double distance_cm, const int target_angle)
    {
        int placeholder = 0;
        const int sign = prepare(speed, placeholder, distance_cm);
        MotorControl::PIDController pid(5.0, 0.1, 0.01, target_angle);

        while (_robot.GetAbsPositionSumCm() / 2 < distance_cm)
        {
            const int correction = static_cast<int>(pid.GetCorrection(_robot.gyroSensor.get_angle()));
            _robot.RunBothMotors(sign * speed + correction, sign * speed - correction);
        }   
    }
    void ForwardPIDControl::Deceleration(int start_speed, int min_speed, double distance_cm, const int target_angle, const bool stop)
    {
        _robot.SetStopAction(ev3fast::MediumMotor::STOP_ACTION_BRAKE);
        const int sign = prepare(min_speed, start_speed, distance_cm);

        MathFunctions::LinearFunction speed_func = get_decel_speed_func(min_speed, start_speed, distance_cm);
        MotorControl::PIDController pid(5.0, 0.1, 0.01, target_angle);
        MathFunctions::LinearFunction correction_weight_func(0, 1);

        while (true)
        {
            const double avg_cm_left = (std::abs(_robot.leftMotor.get_cm_left(distance_cm)) + std::abs(_robot.rightMotor.get_cm_left(distance_cm))) / 2;
            const int correction = static_cast<int>(std::min(1.0, correction_weight_func.Func(_robot.GetSpeedAbsAvg())) * (pid.GetCorrection(static_cast<double>(_robot.gyroSensor.get_angle()))));
            const int speed = speed_func.Func(avg_cm_left) * sign;
            _robot.RunBothMotors(speed + correction, speed - correction);
            if(avg_cm_left < _stop_cm)
            {
                break;
            }
        }
        
        if(stop)
        {
            _robot.StopBothMotors();
            _robot.waitUntilNotMoving2();
        }
    }
}