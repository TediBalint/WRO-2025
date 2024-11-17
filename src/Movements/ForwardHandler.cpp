#include "ForwardHandler.h"
#include <cmath>    
#include <cstdio>   

namespace robot
{
    ForwardHandler::ForwardHandler(Robot &robot)
    : _robot(robot)
    {
        reset_params();
    }

    void ForwardHandler::ForwardCmToAngle(const int speed, const double distance_cm, const int target_angle, const bool stop)
    {

        if(!stop)
        {
            const double acceleration_distance = get_acceleration_distance(distance_cm, stop);
            Acceleration(_start_speed, speed, acceleration_distance, target_angle);
            ForwardMiddle(speed, get_middle_distance(distance_cm, acceleration_distance, stop), int(target_angle));
        }
        else if(abs(distance_cm) >= 24)
        {
            const double acceleration_distance = get_acceleration_distance(distance_cm, stop);
            fprintf(stderr, "accel: %f\tmiddle: %f\tdecel: %f\n", acceleration_distance, get_middle_distance(distance_cm, acceleration_distance, stop), get_deceleartion_distance(distance_cm));
            Acceleration(_start_speed, speed, acceleration_distance, target_angle);
            ForwardMiddle(speed, get_middle_distance(distance_cm, acceleration_distance, stop), target_angle);
            Deceleration(_robot.GetSpeedAvg(), int(_slow_speed), get_deceleartion_distance(distance_cm), int(target_angle), stop);
        }
        else if(abs(distance_cm) < 24)
        {
            Acceleration(_start_speed, speed, get_acceleration_distance(distance_cm, stop), target_angle);
            Deceleration(abs(_robot.GetSpeedAvg()), int(_slow_speed), get_deceleartion_distance(distance_cm), int(target_angle), stop);
        }
    }
    int ForwardHandler::get_gyro_diff(const int target_angle) const
    {
        return target_angle - _robot.gyroSensor.get_angle();
    }
    int ForwardHandler::prepare(int &start_speed, int &max_speed, double &distance_cm)
    {
        _robot.ResetPosition();
        _robot.SetRamp(300, 150);
        int sign = 1;
        if(start_speed < 0 || max_speed < 0 || distance_cm < 0)
        {
            sign = -1;
            start_speed = abs(start_speed);
            max_speed = abs(max_speed);
            distance_cm = abs(distance_cm);
        }
        return sign;
    }
    MathFunctions::LinearFunction ForwardHandler::get_accel_speed_func(const int start_speed, const int max_speed, const double distance_cm) const
    {
        return MathFunctions::LinearFunction::From2PointsMaxSlope(0.0, distance_cm, static_cast<double>(start_speed), static_cast<double>(max_speed), _max_acceleration);
    }
    MathFunctions::LinearFunction ForwardHandler::get_decel_speed_func(const int min_speed, const int start_speed, const double distance_cm) const
    {
        return MathFunctions::LinearFunction::From2PointsMaxSlope(0.0, distance_cm - _stop_cm, static_cast<double>(min_speed), static_cast<double>(start_speed), _max_deceleration);
    }
    int ForwardHandler::get_accel_gyro_correction(const int target_angle, MathFunctions::FunctionHolder& gyro_angle_kp_func, MathFunctions::FunctionHolder& gyro_rate_kp_func) const
    {
        const int abs_avg_speed = abs(_robot.GetSpeedAvg());
        const std::pair<int,int> gyro_values = _robot.gyroSensor.get_angle_and_rate();

        const double rate_diff = gyro_values.second * gyro_rate_kp_func.Func(static_cast<double>(abs_avg_speed));
        const double angle_diff = (target_angle - gyro_values.first) * gyro_angle_kp_func.Func(abs_avg_speed);

        return static_cast<int>(round(rate_diff + angle_diff));
    }
    std::pair<int, int> ForwardHandler::get_accel_speeds(const int start_speed, const int max_speed, MathFunctions::FunctionHolder &speed_func, const int gyro_correction, const int sign) const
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
    void ForwardHandler::set_start_speed(const int start_speed)
    {
        _start_speed = start_speed;
    }
    void ForwardHandler::set_slow_speed(const int slow_speed)
    {
        _slow_speed = slow_speed;
    }
    void ForwardHandler::set_ideal_distance(const double ideal_distance)
    {
        _ideal_distance = ideal_distance;
        update_ideal_accel_decel_distance();
    }
    void ForwardHandler::set_ideal_accel_distance(const double ideal_accel_distance)
    {
        _ideal_acceleration_distance = ideal_accel_distance;
        update_acceleration_deceleration_ratio();
        update_ideal_distance();
    }
    void ForwardHandler::set_ideal_decel_distance(const double ideal_decel_distance)
    {
        _ideal_deceleration_distance = ideal_decel_distance;
        update_acceleration_deceleration_ratio();
        update_ideal_distance();
    }
    void ForwardHandler::set_acceleration_deceleration_ratio(const double acceleration_deceleration_ratio)
    {
        _acceleration_deceleration_ratio = acceleration_deceleration_ratio;
        update_ideal_accel_decel_distance();
    }
    void ForwardHandler::reset_params()
    {
        set_start_speed(_DEFAULT_START_SPEED);
        set_slow_speed(_DEFAULT_SLOW_SPEED);
        set_ideal_distance(_DEFAULT_IDEAL_DISTANCE);
        set_acceleration_deceleration_ratio(_DEFAULT_ACCELERATION_DECELERATION_RATIO);
        _max_acceleration = _DEFAULT_MAX_ACCELERATION;
        _max_deceleration = _DEFAULT_MAX_DECELERATION;
        _stop_cm = _DEFAULT_STOP_CM;
    }
    
    double ForwardHandler::get_acceleration_distance(const double distance, const bool stop) const
    {
        if(!stop)
        {
            return std::min(_ideal_acceleration_distance, std::abs(distance) * distance / std::abs(distance));
        }
        else if(std::abs(distance) >= _ideal_distance)
        {
            return _ideal_acceleration_distance * get_distance_sign(distance);
        }
        else if(std::abs(distance) < _ideal_distance)
        {
            return get_acceleration_from_ratio(distance);
        }
    }
    double ForwardHandler::get_middle_distance(const double distance, const double acceleration_distance, const bool stop) const
    {
        if(!stop)
        {
            return (std::abs(distance) - acceleration_distance) * get_distance_sign(distance);
        }
        else
        {
            return (std::abs(distance) - _ideal_distance) * get_distance_sign(distance);
        }
    }
    double ForwardHandler::get_deceleartion_distance(const double distance) const
    {
        if(std::abs(distance) >= _ideal_distance)
        {
            return _ideal_deceleration_distance * get_distance_sign(distance);
        }
        else
        {
            return get_deceleration_from_ratio(distance);
        }
    }
    double ForwardHandler::get_acceleration_from_ratio(const double distance) const
    {
        return distance / (_acceleration_deceleration_ratio + 1.0) * _acceleration_deceleration_ratio;
    }
    double ForwardHandler::get_deceleration_from_ratio(const double distance) const
    {
        return distance / (_acceleration_deceleration_ratio + 1.0);
    }
    void ForwardHandler::update_ideal_accel_decel_distance()
    {
        _ideal_acceleration_distance = std::abs(get_acceleration_from_ratio(_ideal_distance));
        _ideal_deceleration_distance = std::abs(get_deceleration_from_ratio(_ideal_distance));
    }
    void ForwardHandler::update_acceleration_deceleration_ratio()
    {
        _acceleration_deceleration_ratio = _ideal_acceleration_distance / _ideal_deceleration_distance;
    }
    void ForwardHandler::update_ideal_distance()
    {
        _ideal_distance = _ideal_acceleration_distance + _ideal_deceleration_distance;
    }
    int ForwardHandler::get_distance_sign(const double distance) const
    {
        return distance / std::abs(distance);
    }
}