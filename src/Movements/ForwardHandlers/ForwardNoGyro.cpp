#include "ForwardNoGyro.h"
#include "Math/Functions/LinearFunction.h"
#include "EV3Fast/Devices/Motors/Mediummotor.h"
#include <cmath>
#include <utility>

namespace robot
{
    ForwardNoGyro::ForwardNoGyro(Robot &robot)
    : ForwardHandler(robot)
    {
    }
    void ForwardNoGyro::Acceleration(int start_speed, int max_speed, double distance_cm, const int target_angle)
    {
        int sign = prepare(start_speed, max_speed, distance_cm);
        _robot.SetStopAction(ev3fast::MediumMotor::STOP_ACTION_BRAKE);
        MathFunctions::LinearFunction speed_func = get_accel_speed_func(start_speed, max_speed, distance_cm);
        while (std::abs(_robot.GetPositionSumCm() / 2 < distance_cm))
        {
            std::pair<int, int> p;
            p.first = std::min(max_speed, start_speed + static_cast<int>(speed_func.Func(std::abs(_robot.rightMotor.get_position_cm())))) * sign;
            p.second = std::min(max_speed, start_speed + static_cast<int>(speed_func.Func(std::abs(_robot.leftMotor.get_position_cm())))) * sign;
            _robot.RunBothMotors(p);
        }
        _robot.StopBothMotors();

    }
    void ForwardNoGyro::ForwardMiddle(int speed, double distance_cm, const int target_angle)
    {
        int placeholder = 0;
        const int sign = prepare(speed, placeholder, distance_cm);
        const double MOTOR_KP = 0.7;
        while (std::abs(_robot.GetPositionSumCm()) / 2 < distance_cm)
        {
            const int diff = static_cast<int>(- _robot.GetPositionDiffAngle() * MOTOR_KP);
            _robot.RunBothMotors(sign * speed + diff, sign * speed - diff);
        }
    }
    void ForwardNoGyro::Deceleration(int start_speed, int min_speed, double distance_cm, const int target_angle, const bool stop)
    {

        _robot.SetStopAction(ev3fast::MediumMotor::STOP_ACTION_BRAKE);
        int sign = prepare(min_speed, start_speed, distance_cm);
        MathFunctions::LinearFunction speed_func = get_decel_speed_func(min_speed, start_speed, distance_cm);

        double left_cm_left = 20.0;
        double right_cm_left = 20.0;

        while (left_cm_left > _stop_cm && right_cm_left > _stop_cm)
        {
            left_cm_left = _robot.leftMotor.get_cm_left(distance_cm);
            right_cm_left = _robot.rightMotor.get_cm_left(distance_cm);
            const double avg_cm_left = (left_cm_left + right_cm_left) / 2;

            const double abs_speed_avg = static_cast<double>(abs(_robot.GetSpeedAvg()));

            // const double gyro_correction = ((target_angle - gyro_values.first) * Gyro_Angle_Kp_Func.Func(abs_speed_avg) - gyro_values.second * Gyro_Rate_Kp_Func.Func(abs_speed_avg)) * sign;

            const int left_speed = std::max(min_speed, static_cast<int>(speed_func.Func(avg_cm_left))) * sign;
            const int right_speed = std::max(min_speed, static_cast<int>(speed_func.Func(avg_cm_left))) * sign;

            // const int left_speed = max(min_speed, static_cast<int>(speed_func.Func(avg_cm_left)) + gyro_correction) * sign;
            // const int right_speed = max(min_speed, static_cast<int>(speed_func.Func(avg_cm_left)) - gyro_correction) * sign;
        }
        if(stop)
        {
            _robot.StopBothMotors();
            _robot.waitUntilNotMoving2();
        }
    }
}
