#include "TurnTwoWheelHandler.h"

namespace Robot
{
    TurnTwoWheelLinear::TurnTwoWheelLinear(Robot &robot)
    : TurnHandler(robot)
    {
    }
    void TurnTwoWheelLinear::turn_signed_degrees(const int speed, const int degrees, const int sign)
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
}