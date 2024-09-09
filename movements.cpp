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

#pragma region TurnHandler
    TurnHandler::TurnHandler(Robot &robot)
    : _robot(robot)
    {
    }
    inline void TurnHandler::TurnLeft(const int speed, const int degrees, const bool stop)
    {
        turn_degrees(speed, -degrees, stop);
    }
    inline void TurnHandler::TurnRight(const int speed, const int degrees, const bool stop)
    {
        turn_degrees(speed, degrees, stop);
    }
    inline void TurnHandler::TurnToAngle(int speed, int target_angle, bool stop)
    {
        turn_degrees(speed, target_angle - _robot.gyroSensor.get_angle(), stop);
    }
    inline void TurnHandler::TurnToNextAngleLeft(const int speed, const int angle, const bool stop)
    {
        turn_to_next_angle(speed, -angle, stop);
    }
    inline void TurnHandler::TurnToNextAngleRight(const int speed, const int angle, const bool stop)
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
    inline void TurnHandler::turn_to_next_angle(const int speed, const int round_angle, const bool stop)
    {
        TurnToAngle(speed, static_cast<int>(round(static_cast<double>(_robot.gyroSensor.get_angle() + round_angle) / round_angle) * round_angle), stop);
    }
    inline int TurnHandler::get_target_angle(const int degrees, const int sign)
    {
        return _robot.gyroSensor.get_angle() + degrees * sign;
    }
    inline int TurnHandler::get_gyro_diff(const int target_angle, const int sign)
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

    

}
