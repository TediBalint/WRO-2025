#include "movements.h"
#include "math.h"
#include <cmath>
#include "motorcontrol.h"
#include "robot.h"

namespace robot
{
    using namespace math;
    using namespace std;
    using namespace motorcontrol;

#pragma region Turn
#pragma region TurnHandler
    TurnHandler::TurnHandler(Robot &robot)
    : _robot(robot)
    {
    }
    void TurnHandler::TurnLeft(const int speed, const int degrees, const bool stop)
    {
        turn_degrees(speed, -degrees, stop);
    }
    void TurnHandler::TurnRight(const int speed, const int degrees, const bool stop)
    {
        turn_degrees(speed, degrees, stop);
    }
    void TurnHandler::TurnToAngle(int speed, int target_angle, bool stop)
    {
        turn_degrees(speed, target_angle - _robot.gyroSensor.get_angle(), stop);
    }
    void TurnHandler::TurnToNextAngleLeft(const int speed, const int angle, const bool stop)
    {
        turn_to_next_angle(speed, -angle, stop);
    }
    void TurnHandler::TurnToNextAngleRight(const int speed, const int angle, const bool stop)
    {
        turn_to_next_angle(speed, angle, stop);
    }
    void TurnHandler::turn_degrees(int speed, int degrees, const bool stop)
    {
        int sign = prepare(speed, degrees);
        if(!stop)
        {
            turn_degrees_stop_false(speed, degrees, sign);
            return;
        }
        turn_signed_degrees(speed, degrees, sign);
    }
    void TurnHandler::turn_degrees_stop_false(const int speed, const int degrees, const int sign)
    {
        const double MOTOR_KP = 1.4;
        const int target_angle = _robot.gyroSensor.get_angle() + degrees * sign;
        while ((target_angle - _robot.gyroSensor.get_angle()) * sign > 0)
        {
            const int motor_diff = static_cast<int>(round(_robot.GetPositionDiffAngleAbs() * MOTOR_KP));
            _robot.RunBothMotors((speed + motor_diff) * sign, (speed - motor_diff) * sign);
        }
    }
    void TurnHandler::turn_to_next_angle(const int speed, const int round_angle, const bool stop)
    {
        TurnToAngle(speed, static_cast<int>(round(static_cast<double>(_robot.gyroSensor.get_angle() + round_angle) / round_angle) * round_angle), stop);
    }
    int TurnHandler::get_target_angle(const int degrees, const int sign)
    {
        return _robot.gyroSensor.get_angle() + degrees * sign;
    }
    int TurnHandler::get_gyro_diff(const int target_angle, const int sign)
    {
        return (target_angle - _robot.gyroSensor.get_angle()) * sign;
    }
    int TurnHandler::prepare(int &speed, int &degrees)
    {
        _robot.ResetPosition();
        _robot.SetRamp(100, 100);
        _robot.SetStopAction(MediumMotor::STOP_ACTION_BRAKE);
        int sign = 1;
        if(speed < 0 || degrees < 0)
        {
            sign = -1;
            speed = abs(speed);
            degrees = abs(degrees);
        }
        return sign;
    }
#pragma endregion
#pragma region TurnLinearSlow
    TurnLinearSlow::TurnLinearSlow(Robot &robot)
    : TurnHandler(robot)
    {
    }
    void TurnLinearSlow::turn_signed_degrees(const int speed, const int degrees, const int sign)
    {
        const int SLOWDOWNDEGREE = min(static_cast<int>(static_cast<double>(degrees) / 3.0 * 2.95), 55);
        const int MIN_SPEED = 50;
        const int ERROR_MARGIN = 1;
        const double MOTOR_KP = 1.4;

        const int target_angle = get_target_angle(degrees, sign);

        while (get_gyro_diff(target_angle, sign) > SLOWDOWNDEGREE)
        {
            const int motor_diff = static_cast<int>(round(_robot.GetPositionDiffAngleAbs() * MOTOR_KP));
            _robot.RunBothMotors((speed + motor_diff) * sign, (speed - motor_diff) * -sign);
        }
        LinearFunction func = LinearFunction::From2PointsAbs(static_cast<double>(abs(get_gyro_diff(target_angle, sign))), 0.0, static_cast<double>(_robot.GetSpeedAbsAvg()), static_cast<double>(MIN_SPEED));
        while (true)
        {
            const int gyro_diff = get_gyro_diff(target_angle, sign);
            if(gyro_diff < ERROR_MARGIN)
            {
                _robot.StopBothMotors();
                break;
            }
            const double curr_speed = func.Func(static_cast<double>(gyro_diff));
            const double motor_diff = _robot.GetPositionDiffAngleAbs() * MOTOR_KP;
            _robot.RunBothMotors(static_cast<int>(curr_speed - motor_diff) * sign, static_cast<int>(curr_speed + motor_diff) * -sign);
        }
        _robot.waitUntilNotMoving2();  
    }
#pragma endregion
#pragma region TurnPid
    TurnPid::TurnPid(Robot &robot)
    : TurnHandler(robot)
    {
    }
    void TurnPid::turn_signed_degrees(const int speed, const int degrees, const int sign)
    {
        const int ERROR_MARGIN = 1;
        const int target_angle = get_target_angle(degrees, sign);

        PIDController pid(50.0, 5.0, 0.5, target_angle);
        while (true)
        {
            const int gyro_diff = get_gyro_diff(target_angle, sign);
            if(gyro_diff < ERROR_MARGIN)
            {
                _robot.StopBothMotors();
                break;
            }
            const int speed = static_cast<int>(pid.GetCorrection(static_cast<double>(gyro_diff))) * sign;
            _robot.RunBothMotors(speed, -speed);
        }
        _robot.waitUntilNotMoving2();        
    }
#pragma endregion
#pragma endregion
#pragma region Forward
#pragma region ForwardHandler
    ForwardHandler::ForwardHandler(Robot &robot)
    : robot(robot)
    {
        reset_params();
    }

    void ForwardHandler::ForwardToAngle(const int speed, const double distance_cm, const int target_angle, const bool stop)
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
            Acceleration(_start_speed, speed, acceleration_distance, target_angle);
            ForwardMiddle(speed, get_middle_distance(distance_cm, acceleration_distance, stop), target_angle);
            Deceleration(robot.GetSpeedAvg(), int(_slow_speed), get_deceleartion_distance(distance_cm), int(target_angle), stop);
        }
        else if(abs(distance_cm) < 24)
        {
            Acceleration(_start_speed, speed, get_acceleration_distance(distance_cm, stop), target_angle);
            Deceleration(abs(robot.GetSpeedAvg()), int(_slow_speed), get_deceleartion_distance(distance_cm), int(target_angle), stop);
        }
    }
    int ForwardHandler::get_gyro_diff(const int target_angle) const
    {
        return target_angle - robot.gyroSensor.get_angle();
    }
    int ForwardHandler::prepare(int &start_speed, int &max_speed, double &distance_cm)
    {
        robot.ResetPosition();
        robot.SetRamp(300, 150);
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
    }
    
    double ForwardHandler::get_acceleration_distance(const double distance, const bool stop) const
    {
        if(!stop)
        {
            return min(_ideal_acceleration_distance, abs(distance) * distance / abs(distance));
        }
        else if(abs(distance) >= _ideal_distance)
        {
            return _ideal_acceleration_distance * get_distance_sign(distance);
        }
        else if(abs(distance) < _ideal_distance)
        {
            return get_acceleration_from_ratio(distance);
        }
    }
    double ForwardHandler::get_middle_distance(const double distance, const double acceleration_distance, const bool stop) const
    {
        if(!stop)
        {
            return (abs(distance) - acceleration_distance) * get_distance_sign(distance);
        }
        else
        {
            return (abs(distance) - _ideal_distance) * get_distance_sign(distance);
        }
    }
    double ForwardHandler::get_deceleartion_distance(const double distance) const
    {
        if(abs(distance) >= _ideal_distance)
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
        _ideal_acceleration_distance = abs(get_acceleration_from_ratio(_ideal_distance));
        _ideal_deceleration_distance = abs(get_deceleartion_distance(_ideal_distance));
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
        return distance / abs(distance);
    }
#pragma endregion
#pragma region ForwardLinearControl
    ForwardLinearControl::ForwardLinearControl(Robot &robot) 
    : ForwardHandler(robot)
    {
    }
    void ForwardLinearControl::Acceleration(int start_speed, int max_speed, double distance_cm, const int target_angle)
    {
        LinearFunction Gyro_Angle_Kp_Func(0.01, 0);
        LinearFunction Gyro_Rate_Kp_Func(0.003, 0);

        int sign = prepare(start_speed, max_speed, distance_cm);


    }
    void ForwardLinearControl::ForwardMiddle(int speed, double distance_cm, const int target_angle)
    {
    }
    void ForwardLinearControl::Deceleration(int start_speed, int min_speed, double distance_cm, const int target_angle, const bool stop)
    {
    }
#pragma endregion
#pragma endregion
}
