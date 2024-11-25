#include "ForwardProportionalControl.h"
#include <utility>
#include <cmath>

namespace robot
{
    ForwardProportionalControl::ForwardProportionalControl
    (
        Robot &robot, 
        const MathFunctions::FunctionHolder &acceleration_motor_pos_function,
        const MathFunctions::FunctionHolder &acceleration_gyro_angle_kp_function,
        const MathFunctions::FunctionHolder &acceleration_gyro_rate_kp_function,
        const double middle_gyro_kp,
        const double middle_motor_kp,
        const MathFunctions::FunctionHolder &deceleration_motor_pos_function,
        const MathFunctions::FunctionHolder &deceleration_gyro_angle_kp_function,
        const MathFunctions::FunctionHolder &deceleration_gyro_rate_kp_function
    )
    : ForwardHandler(robot), 
    _acceleration_motor_pos_function(acceleration_motor_pos_function),
    _acceleration_gyro_angle_kp_function(acceleration_gyro_angle_kp_function),
    _acceleration_gyro_rate_kp_function(acceleration_gyro_rate_kp_function),
    _middle_gyro_kp(middle_gyro_kp),
    _middle_motor_kp(middle_motor_kp),
    _deceleration_motor_pos_function(deceleration_motor_pos_function),
    _deceleration_gyro_angle_kp_function(deceleration_gyro_angle_kp_function),
    _deceleration_gyro_rate_kp_function(deceleration_gyro_rate_kp_function)
    {
    }
    void ForwardProportionalControl::Acceleration(int start_speed, int max_speed, double distance_cm, const int target_angle)
    {
        fprintf(stderr, "prepearing to accelerate...\n");
        int sign = prepare(start_speed, max_speed, distance_cm);
        while (std::abs(_robot.GetPositionSumCm()) / 2 < distance_cm)
        {
            // fprintf(stderr, "getting gyro_correction...\n");
            const int gyro_correction = get_accel_gyro_correction(target_angle, _acceleration_gyro_angle_kp_function, _acceleration_gyro_rate_kp_function);
            // fprintf(stderr, "got gyro_correction, getting_accel_speeds...\n");
            std::pair<int, int> speeds = get_accel_speeds(start_speed, max_speed, _acceleration_motor_pos_function, gyro_correction, sign);
            // fprintf(stderr, "got accel_speeds, running both motors with: left -> %d\tright -> %d...\n", speeds.first, speeds.second);
            _robot.RunBothMotors(speeds);
            // fprintf(stderr, "run both motors\n");

        }
        fprintf(stderr, "end of acceleration...\n");
    }
    void ForwardProportionalControl::ForwardMiddle(int speed, double distance_cm, const int target_angle)
    {
        int placeholder = 0;
        const int sign = prepare(speed, placeholder, distance_cm);
        while (std::abs(_robot.GetPositionSumCm()) / 2 < distance_cm)
        {
            const int diff = static_cast<int>(get_gyro_diff(target_angle) * _middle_gyro_kp - _robot.GetPositionDiffAngle() * _middle_motor_kp);
            _robot.RunBothMotors(sign * speed + diff, sign * speed - diff);
        }
    }
    void ForwardProportionalControl::Deceleration(int start_speed, int min_speed, double distance_cm, const int target_angle, const bool stop)
    {
        _robot.SetStopAction(ev3fast::MediumMotor::STOP_ACTION_BRAKE);
        int sign = prepare(min_speed, start_speed, distance_cm);

        int left_angle_left = 100;
        int right_angle_left = 100;
    
        int distance_angles = static_cast<int>(distance_cm * ev3fast::MediumMotor::_ANGLE_TO_CM);

        const int _stop_angle = static_cast<int>(_stop_cm * ev3fast::MediumMotor::_ANGLE_TO_CM);
        while (left_angle_left > _stop_angle && right_angle_left > _stop_angle)
        {
            left_angle_left = _robot.leftMotor.get_angles_left(distance_angles);
            right_angle_left = _robot.rightMotor.get_angles_left(distance_angles);
            const int avg_angles_left = (left_angle_left + right_angle_left) / 2;

            const double abs_speed_avg = static_cast<double>(abs(_robot.GetSpeedAvg()));

            std::pair<int, int> gyro_values = _robot.gyroSensor.get_angle_and_rate();
            const double gyro_correction = ((target_angle - gyro_values.first) * _deceleration_gyro_angle_kp_function.Func(abs_speed_avg) - gyro_values.second * _deceleration_gyro_rate_kp_function.Func(abs_speed_avg));
 
            const int left_speed = std::max(min_speed, static_cast<int>(_deceleration_motor_pos_function.Func(avg_angles_left))) * sign + gyro_correction;
            const int right_speed = std::max(min_speed, static_cast<int>(_deceleration_motor_pos_function.Func(avg_angles_left))) * sign - gyro_correction;
        }
        if(stop)
        {
            _robot.StopBothMotors();
            _robot.waitUntilNotMoving2();
        }
    }
    std::pair<int, int> ForwardProportionalControl::get_accel_speeds(const int start_speed, const int max_speed, const MathFunctions::FunctionHolder &speed_func, const int gyro_correction, const int sign) const
    {
        std::pair<int, int> p;
        if(gyro_correction <= _GYRO_CORRECTION_THRESHOLD)
        {   
            fprintf(stderr, "speed: %d\tright_motor_pos: %d\n",static_cast<int>(speed_func.Func(std::abs(_robot.rightMotor.get_position_angle()))), std::abs(_robot.rightMotor.get_position_angle()));
            p.first = std::min(max_speed, start_speed + static_cast<int>(speed_func.Func(std::abs(_robot.rightMotor.get_position_angle())))) * sign + gyro_correction;
            p.second = std::min(max_speed, start_speed + static_cast<int>(speed_func.Func(std::abs(_robot.leftMotor.get_position_angle())))) * sign - gyro_correction;
        }
        else
        {
            const double avg_pos = _robot.GetPositionAvgAngle() / 2;
            p.first = std::min(max_speed, start_speed + static_cast<int>(speed_func.Func(avg_pos))) * sign + gyro_correction;
            p.second = std::min(max_speed, start_speed + static_cast<int>(speed_func.Func(avg_pos))) * sign - gyro_correction;
        }
        return p;
    }
}