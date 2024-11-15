#include "ForwardLinearControl.h"

namespace robot
{
    ForwardLinearControl::ForwardLinearControl(Robot &robot) 
    : ForwardHandler(robot)
    {
    }
    void ForwardLinearControl::Acceleration(int start_speed, int max_speed, double distance_cm, const int target_angle)
    {
        MathFunctions::LinearFunction Gyro_Angle_Kp_Func(0.01, 0);
        MathFunctions::LinearFunction Gyro_Rate_Kp_Func(0.003, 0);

        int sign = prepare(start_speed, max_speed, distance_cm);
        MathFunctions::LinearFunction speed_func = get_accel_speed_func(start_speed, max_speed, distance_cm);
        while (abs(_robot.GetPositionSumCm()) / 2 < distance_cm)
        {
            const int gyro_correction = get_accel_gyro_correction(target_angle, Gyro_Angle_Kp_Func, Gyro_Rate_Kp_Func);
            _robot.RunBothMotors(get_accel_speeds(start_speed, max_speed, speed_func, gyro_correction, sign));
        }
    }
    void ForwardLinearControl::ForwardMiddle(int speed, double distance_cm, const int target_angle)
    {
        int placeholder = 0;
        const int sign = prepare(speed, placeholder, distance_cm);
        const double GYRO_KP = 20.0;
        const double MOTOR_KP = 0.7;
        while (abs(_robot.GetPositionSumCm()) / 2 < distance_cm)
        {
            const int diff = static_cast<int>(get_gyro_diff(target_angle) * GYRO_KP - _robot.GetPositionDiffAngle() * MOTOR_KP);
            _robot.RunBothMotors(sign * speed + diff, sign * speed - diff);
        }
        
    }
    void ForwardLinearControl::Deceleration(int start_speed, int min_speed, double distance_cm, const int target_angle, const bool stop)
    {
        MathFunctions::LinearFunction Gyro_Angle_Kp_Func(0.005, 0.5);
        MathFunctions::LinearFunction Gyro_Rate_Kp_Func(0, 0);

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

            std::pair<int, int> gyro_values = _robot.gyroSensor.get_angle_and_rate();
            const double gyro_correction = ((target_angle - gyro_values.first) * Gyro_Angle_Kp_Func.Func(abs_speed_avg) - gyro_values.second * Gyro_Rate_Kp_Func.Func(abs_speed_avg));
            // const double gyro_correction = ((target_angle - gyro_values.first) * Gyro_Angle_Kp_Func.Func(abs_speed_avg) - gyro_values.second * Gyro_Rate_Kp_Func.Func(abs_speed_avg)) * sign;

            const int left_speed = std::max(min_speed, static_cast<int>(speed_func.Func(avg_cm_left))) * sign + gyro_correction;
            const int right_speed = std::max(min_speed, static_cast<int>(speed_func.Func(avg_cm_left))) * sign - gyro_correction;

            // const int left_speed = max(min_speed, static_cast<int>(speed_func.Func(avg_cm_left)) + gyro_correction) * sign;
            // const int right_speed = max(min_speed, static_cast<int>(speed_func.Func(avg_cm_left)) - gyro_correction) * sign;
        }
        if(stop)
        {
            _robot.StopBothMotors();
            _robot.waitUntilNotMoving2();
        }
    }
    int ForwardLinearControl::get_accel_gyro_correction(const int target_angle, MathFunctions::LinearFunction& gyro_angle_kp_func, MathFunctions::LinearFunction& gyro_rate_kp_func) const
    {
        const int abs_avg_speed = abs(_robot.GetSpeedAvg());
        const std::pair<int,int> gyro_values = _robot.gyroSensor.get_angle_and_rate();

        const double rate_diff = gyro_values.second * gyro_rate_kp_func.Func(static_cast<double>(abs_avg_speed));
        const double angle_diff = (target_angle - gyro_values.first) * gyro_angle_kp_func.Func(abs_avg_speed);

        return static_cast<int>(round(rate_diff + angle_diff));
    }
    std::pair<int, int> ForwardLinearControl::get_accel_speeds(const int start_speed, const int max_speed, MathFunctions::LinearFunction &speed_func, const int gyro_correction, const int sign) const
    {
        std::pair<int, int> p;
        if(gyro_correction <= _GYRO_CORRECTION_THRESHOLD)
        {
            p.first = std::min(max_speed, start_speed + static_cast<int>(speed_func.Func(std::abs(_robot.leftMotor.get_position_cm())))) * sign + gyro_correction;
            p.second = std::min(max_speed, start_speed + static_cast<int>(speed_func.Func(std::abs(_robot.rightMotor.get_position_cm())))) * sign - gyro_correction;
        }
        else
        {
            const double avg_pos = _robot.GetAbsPositionSumCm() / 2;
            p.first = std::min(max_speed, start_speed + static_cast<int>(speed_func.Func(avg_pos))) * sign + gyro_correction;
            p.second = std::min(max_speed, start_speed + static_cast<int>(speed_func.Func(avg_pos))) * sign - gyro_correction;
        }
        return p;
    }
}